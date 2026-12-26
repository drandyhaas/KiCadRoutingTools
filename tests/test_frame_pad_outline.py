"""A pad's OWN outline goes with it when the board is turned over or rotated for a fan-out (bga_fanout.flip_frame,
rotate_frame).

  python3 tests/test_frame_pad_outline.py

The two frames moved a pad's centre, sizes and tilt and left its `polygons` where they were: on the turned board a custom
or a chamfered pad's copper stood mirrored away from its pad. The obstacle map and the checker measure the outline, so
the empty place was guarded and the pad itself stood open.

Turning a board is an isometry: the distance from any point to any pad is the same before and after, measured at the
point's own place in the frame. Held here for a custom pad drawn to one side of its anchor, a chamfered pad, a padstack
whose back copper is smaller, one whose back copper is a custom shape, and a plain pad (the control), in the flip, a quarter
turn and a turn of 30 degrees."""
import math
import os
import random
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

from bga_fanout.flip_frame import other_layer, to_front_frame  # noqa: E402
from bga_fanout.rotate_frame import forward_transform, to_axis_aligned_frame  # noqa: E402
from check_drc import point_to_pad_distance  # noqa: E402
from kicad_parser import pad_on_layer, parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- {got}'))


def board(turn):
    """the board as text: U1, the part the frames turn for, at `turn` degrees, and Q1 with a pad of each kind"""
    balls = '\n'.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {c - 1.5} {r - 1.5} {turn}) (size 0.4 0.4) (layers "B.Cu" "B.Mask"))'
                      for r in range(4) for c in range(4))
    return f"""(kicad_pcb (version 20241229) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (footprint "t:BGA" (layer "B.Cu") (at 20 15 {turn})
    (property "Reference" "U1" (at 0 -4) (layer "B.SilkS"))
{balls}
  )
  (footprint "t:Q" (layer "F.Cu") (at 8 6 20)
    (property "Reference" "Q1" (at 0 -4) (layer "F.SilkS"))
    (pad "1" smd custom (at -2 0 20) (size 0.4 0.4) (layers "F.Cu" "F.Mask")
      (options (clearance outline) (anchor rect))
      (primitives (gr_poly (pts (xy 0 -0.2) (xy 1.6 -0.2) (xy 1.6 0.9) (xy 0 0.3)) (width 0) (fill yes))))
    (pad "2" smd roundrect (at 2 1 20) (size 1.2 0.7) (layers "F.Cu" "F.Mask") (roundrect_rratio 0)
      (chamfer_ratio 0.4) (chamfer top_left))
    (pad "3" smd rect (at 1 -2 20) (size 1.1 0.5) (layers "F.Cu" "F.Mask"))
    (pad "4" thru_hole oval (at -1 3 20) (size 2.4 1.5) (drill 0.8) (layers "*.Cu" "*.Mask")
      (padstack (mode front_inner_back) (layer "Inner" (shape circle) (size 1.5 1.5)) (layer "B.Cu" (shape rect) (size 2 1.2))))
    (pad "5" thru_hole oval (at 3 3 20) (size 2 1) (drill 0.6) (layers "*.Cu" "*.Mask")
      (padstack (mode custom) (layer "B.Cu" (shape custom) (size 1.4 1.2) (options (anchor rect))
        (primitives (gr_poly (pts (xy 0 -0.6) (xy 1.5 -0.2) (xy 1.1 0.6) (xy 0 0.6)) (width 0) (fill yes))))))
  )
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


rng = random.Random(1)
with tempfile.TemporaryDirectory() as td:
    for name, turn in (('turned over', 0), ('a quarter turn', 90), ('a turn of 30 degrees', 30)):
        path = os.path.join(td, f'{turn}.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(board(turn))
        pcb = parse_kicad_pcb(path)
        if turn:
            got, fn, layer = to_axis_aligned_frame(pcb, 'U1')[0], forward_transform(pcb, 'U1'), lambda L: L
        else:
            got, fn = to_front_frame(pcb, 'U1')
            layer = other_layer
        for p, q in zip(pcb.footprints['Q1'].pads, got.footprints['Q1'].pads):
            if p.pad_number in '125' and not p.polygons or p.pad_number in '45' and not p.layer_copper:
                raise SystemExit(f'BROKEN TEST: pad {p.pad_number} came without the copper of its own it is here for')
            worst = 0.0
            for L in ('F.Cu', 'B.Cu'):
                a, b = pad_on_layer(p, L), pad_on_layer(q, layer(L))
                for _ in range(300):
                    x, y = p.global_x + rng.uniform(-3, 3), p.global_y + rng.uniform(-3, 3)
                    worst = max(worst, abs(point_to_pad_distance(x, y, a) - point_to_pad_distance(*fn(x, y), b)))
            check(f'{name}: pad {p.pad_number} ({p.shape}) stands off every point as before', worst < 1e-6, f'{worst:.3f} mm')
            if p.copper_box:
                w = lambda r: tuple(sorted((r.copper_box[2] - r.copper_box[0], r.copper_box[3] - r.copper_box[1])))       # noqa: E731
                x0, y0, x1, y1 = q.copper_box
                xs, ys = zip(*(pt for poly in q.polygons for pt in poly))
                check(f'{name}: ...and the box of its copper is about it', x0 - 1e-3 <= min(xs) - q.global_x and max(xs) - q.global_x <= x1 + 1e-3
                      and y0 - 1e-3 <= min(ys) - q.global_y and max(ys) - q.global_y <= y1 + 1e-3 and (turn == 30 or math.dist(w(p), w(q)) < 1e-6), q.copper_box)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
