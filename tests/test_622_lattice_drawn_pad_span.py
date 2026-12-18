#!/usr/bin/env python3
"""A pad drawn as a long strip is measured where its copper is, not over its whole reach (awx/lattice_array.py:
Array._rb_cuts, a drawn pad's span).

  python3 tests/test_622_lattice_drawn_pad_span.py

_rb_cuts measures each pad against the lattice's steps within its span: the points round its centre as far as its
reach (its copper's farthest point) and the bar. A pad drawn as a frame or a long strip -- a shield's -- reaches every
point of the lattice from its centre while its copper crosses a few of them, and every step was then measured
against its polygons, sample by sample: one fan-out of a 100-pin part beside such a shield read 1.7 million samples a
call against 335 vertices, 160 s and 13 GB a reading. A drawn pad's copper is its polygons alone, so its span is cut to
their box widened by the bar.

An 8 x 8 ball array, and a pad of another net drawn as a strip running in between two of its rows past its first
columns (as a shield's frame clips a lattice's edge), with a square of the same pad far off (so its reach spans the
whole array):
1. every layer's cut steps are the ones a scalar reading of every step against every pad cuts (each step sampled every
   0.01 mm with point_to_pad_distance, as _rb_cuts' own scalar fallback reads one);
2. the strip cuts steps (the steps across it), so 1. is no empty agreement;
3. the steps measured against the drawn pad are a small part of those its reach spans (the change detector: before,
   every step of the lattice was measured against it).
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
from check_drc import point_to_pad_distance  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH = 8, 0.8
AX, AY = 9.3, 12.2                      # the drawn pad's anchor, beside the array's corner row


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board():
    """the ball array at (10, 10), a net a ball; the GND pad drawn as a strip between the rows at y 12.0 and 12.4 from
    off the array to x 11.2 (its copper 0.17 mm from each row, so their points stay open and the steps across it do
    not) and a square 29 mm off"""
    names = ['GND'] + [f'U1_{i}' for i in range(N * N)]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[f"U1_{i}"]} "U1_{i}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    strip = ' '.join(f'(xy {x} {y})' for x, y in ((-3, -0.03), (1.9, -0.03), (1.9, 0.03), (-3, 0.03)))
    square = ' '.join(f'(xy {x} {y})' for x, y in ((25, 12), (26, 12), (26, 13), (25, 13)))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at 10 10)
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
  (footprint "t:SHIELD" (layer "F.Cu") (at {AX} {AY})
    (property "Reference" "J1" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd custom (at 0 0) (size 0.06 0.06) (layers "F.Cu" "F.Mask") (net {num['GND']} "GND")
      (options (clearance outline) (anchor circle))
      (primitives (gr_poly (pts {strip}) (width 0) (fill yes)) (gr_poly (pts {square}) (width 0) (fill yes))))
  )
  (gr_rect (start 0 0) (end 42 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


SEEN = {}
_orig_cuts, _orig_poly = RE.Array._rb_cuts, RE._PadForm.poly_dist


def _spy_cuts(self, layers, near, on, rch, more, thr, balls_, steps_):
    """_rb_cuts as it is, its inputs kept for the scalar reading"""
    SEEN.update(free={l_: set(self.free[l_]) for l_ in layers}, near=list(near), on={l_: list(on[l_]) for l_ in layers},
                rch=dict(rch), more=dict(more), thr=thr, balls=set(balls_), steps=tuple(steps_), m=self.m)
    return _orig_cuts(self, layers, near, on, rch, more, thr, balls_, steps_)


def _spy_poly(p, x, y):
    if getattr(p, 'component_ref', '') == 'J1':
        SEEN['measured'] = SEEN.get('measured', 0) + int(getattr(x, 'size', 1))
    return _orig_poly(p, x, y)


def one(R, p, a, b, thr_, rc):
    """the scalar reading of step a-b against pad p (_rb_cuts' own fallback)"""
    qa, qb = R.xy(a), R.xy(b)
    ux, uy = qb[0] - qa[0], qb[1] - qa[1]
    ln = math.hypot(ux, uy)
    t_ = max(0.0, min(1.0, ((p.global_x - qa[0]) * ux + (p.global_y - qa[1]) * uy) / (ln * ln)))
    if math.hypot(qa[0] + t_ * ux - p.global_x, qa[1] + t_ * uy - p.global_y) > rc:
        return False
    if point_to_pad_distance(qa[0], qa[1], p) <= 1e-9 or point_to_pad_distance(qb[0], qb[1], p) <= 1e-9:
        return False
    n_ = max(2, int(ln / 0.01))
    return any(point_to_pad_distance(qa[0] + ux * t / n_, qa[1] + uy * t / n_, p) < thr_ for t in range(1, n_))


def reference(R, only=None):
    """every layer's cut steps, read step by step: a step out of a point a track may stand on (or a ball) to another,
    along the lattice's steps -- and a ball's m points on along a row or column where the point beside it is no
    track's -- that a pad on the layer cuts"""
    m, out = SEEN['m'], {}
    for l_ in LAYERS:
        E = SEEN['free'][l_] | SEEN['balls']
        pads = [p for p in SEEN['on'][l_] if only is None or p.component_ref == only]
        steps = {a: list(SEEN['steps']) for a in E}
        if m > 1:
            for b_ in SEEN['balls']:
                steps[b_] = steps.get(b_, []) + [(m * da, m * dc) for da, dc in ((1, 0), (-1, 0), (0, 1), (0, -1))
                                                 if (b_[0] + da, b_[1] + dc) not in SEEN['free'][l_]]
        cut = set()
        for a, ss in steps.items():
            for da, dc in ss:
                b = (a[0] + da, a[1] + dc)
                if b not in E:
                    continue
                for p in pads:
                    t_ = SEEN['thr'] + SEEN['more'][id(p)]
                    if one(R, p, a, b, t_, SEEN['rch'][id(p)] + t_):
                        cut |= {(a, b), (b, a)}
                        break
        out[l_] = cut
    return out


def main():
    RE.Array._rb_cuts, RE._PadForm.poly_dist = _spy_cuts, staticmethod(_spy_poly)
    try:
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, 'b.kicad_pcb')
            with open(path, 'w') as f:
                f.write(board())
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
        J1 = pcb.footprints['J1'].pads[0]
        check('the drawn pad is read as polygons, its reach past the whole array',
              bool(getattr(J1, 'polygons', None)) and RE.pad_reach(J1) > 25, RE.pad_reach(J1))
        R = RE.Array(pcb, 'U1', LAYERS, RULES, (30.0, 12.8))
    finally:
        RE.Array._rb_cuts, RE._PadForm.poly_dist = _orig_cuts, staticmethod(_orig_poly)
    check('the lattice read the drawn pad', any(p is J1 for p in SEEN.get('near', ())))
    ref = reference(R)
    for l_ in LAYERS:
        check(f'1. {l_}: the cut steps are the scalar reading\'s ({len(ref[l_])})', R.cut[l_] == ref[l_],
              (sorted(R.cut[l_] - ref[l_])[:4], sorted(ref[l_] - R.cut[l_])[:4]))
    by_strip = reference(R, only='J1')['F.Cu']
    check(f'2. the strip cuts the steps across it ({len(by_strip)})', len(by_strip) >= 2 * 3, len(by_strip))
    full = 0
    for a in set().union(*(SEEN['free'][l_] for l_ in LAYERS)) | SEEN['balls']:
        for da, dc in SEEN['steps']:
            qa, qb = R.xy(a), R.xy((a[0] + da, a[1] + dc))
            full += max(2, int(math.hypot(qb[0] - qa[0], qb[1] - qa[1]) / 0.01)) - 1
    got = SEEN.get('measured', 0)
    check(f'3. the samples measured against the drawn pad ({got}) are a small part of its reach\'s ({full})',
          0 < got * 5 < full, (got, full))
    print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    raise SystemExit(main())
