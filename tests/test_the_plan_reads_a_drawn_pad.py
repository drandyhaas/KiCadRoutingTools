#!/usr/bin/env python3
"""THE PLAN OF ALL NETS READS A PAD DRAWN AS A SHAPE OF ITS OWN BY ITS OUTLINE (plan_together._paint), not by the box round it.

  python3 tests/test_the_plan_reads_a_drawn_pad.py

A ground pad drawn as a frame round a whole board is all board by its box. The plan drew the pads of the nets it routes that way, so with one on either
face it found 222 of 233 nets of a board "with no way", and the search routed them one by one. By its outline every net has its route in the plan.

1. The cells it closes round a drawn pad are those the router's own map closes: a frame and a comb, for a track and for a via.
2. route.py on a board of two layers with such a pad on both: the plan has a route for each net, and all are laid.
3. ...and one inside a hole of a pad drawn as a ring stays shut in: the pad's copper is a wall all round.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), os.path.join(ROOT, 'tests')]
import obstacle_map as OM  # noqa: E402
import plan_together as PT  # noqa: E402
from kicad_parser import Pad  # noqa: E402
from routing_config import GridCoord  # noqa: E402
from run_utils import tool  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:500]}' if detail != '' and not good else ''))


def frame(half, wide):
    """a square frame round (0, 0) as one outline, the slit between its two rings at the left"""
    a, b = half + wide, half
    return [(-a, 0.0), (-a, -a), (a, -a), (a, a), (-a, a), (-a, 0.0), (-b, 0.0), (-b, b), (b, b), (b, -b), (-b, -b), (-b, 0.0)]


# ---- 1
H, comb = 0.1, [(x + d, 0.0 if (k + j) % 2 else 2.0) for k, x in enumerate(np.arange(0, 6, 0.8).tolist()) for j, d in enumerate((0.0, 0.4))] + [(6.4, 3.0), (0.0, 3.0)]
for what, ring, (i, j) in (('a frame', frame(3.0, 0.5), (0, 0)), ('a comb', comb, (14, 5))):          # (a cell inside the one, between two teeth of the other)
    P = np.array(ring)
    size, middle = P.max(0) - P.min(0), (P.max(0) + P.min(0)) / 2
    pad = Pad(component_ref='J1', pad_number='1', global_x=float(middle[0]), global_y=float(middle[1]), local_x=0.0, local_y=0.0, size_x=float(size[0]), size_y=float(size[1]),
              shape='custom', layers=['F.Cu'], net_id=1, net_name='A', polygons=[ring])
    pcb = types.SimpleNamespace(nets={1: types.SimpleNamespace(pads=[pad])}, segments=[], vias=[], board_info=types.SimpleNamespace(copper_layers=['F.Cu', 'B.Cu']))
    I0, J0, W, HH = -60, -60, 140, 120
    for kind, more in (('a track', dict(axis_steps=True)), ('a via', dict(via_mover=True))):
        got = PT._paint(pcb, [1], ['F.Cu', 'B.Cu'], 0.2, 0.15, H, I0, J0, W, HH, **more)[0] != 0
        want = np.zeros((HH, W), bool)
        if 'axis_steps' in more:
            gx, gy, nx, m = OM.polygon_pad_track_mask(ring, GridCoord(H), 0.25, H / 2)
        else:
            gx, gy, nx, _ny, inside, off = OM._rasterize_polygon_box(ring, GridCoord(H), 0.25)
            m = inside | (off <= 0.25 - 1e-6)
        x, y = OM._box_masked_cells(gx, gy, nx, m)
        want[y - J0, x - I0] = True
        check(f"1. {what}, for {kind}: the cells of the router's map", np.array_equal(got, want) and got.any() and not got[j - J0, i - I0], int((got != want).sum()))


# ---- 2, 3
def board(path, pads, frames=True, ring=False):
    """30 mm square, two layers; PADS: [(ref, x, y, net)] small pads; FRAMES: a ground pad drawn round the board on each face; RING: a pad of net R drawn round (15, 15) on the front, a small one of S inside"""
    names = ['', 'GND', *sorted({n for *_r, n in pads} | ({'R'} if ring else set()))]
    net = lambda n: f'(net {names.index(n)} "{n}")'                 # noqa: E731
    ids = iter(range(1, 10 ** 6))
    u = lambda: '00000000-0000-4000-8000-%012d' % next(ids)        # noqa: E731

    def drawn(ref, x, y, pts, n, layer):
        return (f'  (footprint "t:{ref}" (layer "{layer}") (uuid "{u()}") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{u()}"))\n'
                f'    (pad "1" smd custom (at {pts[0][0]:.4f} {pts[0][1]:.4f}) (size 0.3 0.3) (layers "{layer}") {net(n)} (uuid "{u()}") (options (clearance outline) (anchor circle))\n'
                f'      (primitives (gr_poly (pts {" ".join(f"(xy {a - pts[0][0]:.4f} {b - pts[0][1]:.4f})" for a, b in pts)}) (width 0) (fill yes)))))\n')
    its = [f'  (footprint "t:p" (layer "F.Cu") (uuid "{u()}") (at {x} {y})\n    (property "Reference" "{r}" (at 0 -1 0) (layer "F.SilkS") (uuid "{u()}"))\n'
           f'    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") {net(n)} (uuid "{u()}")))\n' for r, x, y, n in pads]
    if frames:
        its += [drawn('J1', 15, 15, frame(13.0, 1.0), 'GND', 'F.Cu'), drawn('J2', 15, 15, frame(13.0, 1.0), 'GND', 'B.Cu')]
    if ring:
        its += [drawn('J3', 15, 15, frame(2.0, 1.0), 'R', 'F.Cu')]
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))\n'
                 + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(names)) + ''.join(its)
                 + f'  (gr_rect (start 0 0) (end 30 30) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "{u()}"))\n)\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'net_settings': {'classes': [dict(name='Default', clearance=0.2, track_width=0.2, via_diameter=0.6, via_drill=0.3)]}}, fh)


def route(path):
    """(the plan's own line: how many of how many, the summary)"""
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), path, path[:-10] + '_out.kicad_pcb', '--nets', '*', '--track-width', '0.2', '--clearance', '0.2', '--via-size', '0.6', '--via-drill', '0.3', '--grid-step', '0.1'],
                       capture_output=True, text=True, encoding='utf-8')
    m, js = re.search(r'^Plan: (\d+) of (\d+) net\(s\) routed by a plan', r.stdout, re.M), re.findall(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not js:
        raise SystemExit(f'BROKEN TEST: route.py (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
    return m and (int(m.group(1)), int(m.group(2))), json.loads(js[-1])


with tempfile.TemporaryDirectory() as td:
    at = os.path.join(td, 'a.kicad_pcb')
    board(at, [(f'P{k}{e}', x, y, f'N{k}') for k in range(4) for e, (x, y) in enumerate(((5 + 5 * k, 6), (20 - 5 * k, 24)))])
    plan, js = route(at)
    check('2. the plan has a route for each of the four nets and joins the two frames', plan and plan[0] == plan[1] >= 4, plan)
    check('2. ...and every net is laid', not js.get('failed_single') and not js.get('open_nets') and not js.get('open_single'), {k: js.get(k) for k in ('failed_single', 'open_single', 'open_nets')})
    at = os.path.join(td, 'b.kicad_pcb')
    board(at, [('P1', 15, 15, 'S'), ('P2', 15, 25, 'S')], frames=False, ring=True)
    plan, js = route(at)
    from kicad_parser import parse_kicad_pcb
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(at[:-10] + '_out.kicad_pcb')
    s = [t for t in p.segments if p.nets[t.net_id].name == 'S']
    wall = lambda x, y: 1.9 < max(abs(x - 15), abs(y - 15)) < 3.1       # noqa: E731
    on = [t for t in s if t.layer == 'F.Cu' and any(wall(t.start_x + (t.end_x - t.start_x) * f / 20, t.start_y + (t.end_y - t.start_y) * f / 20) for f in range(21))]
    check("3. out of a ring drawn round it a net goes under it, by the other layer: no track of it on the ring's copper", s and not on and any(t.layer == 'B.Cu' for t in s), [(t.layer, t.start_x, t.start_y, t.end_x, t.end_y) for t in on or s])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
