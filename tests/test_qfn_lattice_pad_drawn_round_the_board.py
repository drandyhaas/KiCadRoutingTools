#!/usr/bin/env python3
"""A PAD DRAWN WITH THOUSANDS OF CORNERS is measured against a part's lattice a part of the points at a time (lattice_array._PadForm.poly_dist).

  python3 tests/test_qfn_lattice_pad_drawn_round_the_board.py

A ground pad drawn round a whole board, 157 mm by 171 with 5367 corners, stood within its own reach of every point of a 7 mm part's lattice. All points
against all corners were 2 GB an array, ten of them at once, and the samples of the steps between the points twenty times that: the fan-out never ended, and
the machine ended it at 13 GB. The part is led out in 0.5 GB now, by the same readings.

1. The reading: what check_drc.point_to_pad_distance says of each point, inside, on the drawing and outside; and what it holds at once.
2. A fine-pitch part inside such a pad: the lattice lays it, every lane out, as it does without the pad.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import tracemalloc
import types

import numpy as np

try:
    import resource
except ImportError:                 # (Windows has none)
    resource = None

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import tool  # noqa: E402
import lattice_array as LA  # noqa: E402
from check_drc import _point_to_polys_distance  # noqa: E402
from test_qfn_lattice_ties import BODY, _pins  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:400]}' if detail != '' and not good else ''))


def frame(half, wide, n):
    """a frame round (0, 0), its inside `half` off the middle and `wide` broad, scalloped, as one ring of 2 `n` corners and the slit between its two outlines"""
    def side(r, k):
        a = 2 * math.pi * k / (n - 1)
        q = max(abs(math.cos(a)), abs(math.sin(a)))
        return ((r + 0.05 * math.sin(40 * a)) * math.cos(a) / q, (r + 0.05 * math.sin(40 * a)) * math.sin(a) / q)
    return [side(half + wide, k) for k in range(n)] + [side(half, k) for k in reversed(range(n))]


# ---- 1
ring, blob = frame(9.0, 1.0, 1500), [(3.0, 3.0), (4.0, 3.0), (4.0, 4.5), (3.4, 3.6)]
pad = types.SimpleNamespace(polygons=[ring, blob, []])
rng = np.random.default_rng(5)
X = np.concatenate([rng.uniform(-11, 11, 500), [p[0] for p in ring[::60]], rng.uniform(2.5, 4.5, 60)])
Y = np.concatenate([rng.uniform(-11, 11, 500), [p[1] for p in ring[::60]], rng.uniform(2.5, 5.0, 60)])
want = np.array([_point_to_polys_distance(float(x), float(y), pad.polygons[:2]) for x, y in zip(X, Y)])
got = LA._PadForm.poly_dist(pad, X, Y)
check('1. each point as the check of the copper reads it', np.abs(got - want).max() < 1e-9 and (got[want == 0] == 0).all() and 0 < (got == 0).sum() < len(got), np.abs(got - want).max())
gx, gy = np.meshgrid(np.linspace(-6, 6, 80), np.linspace(-6, 6, 80))
tracemalloc.start()
got = LA._PadForm.poly_dist(pad, gx, gy)
held = tracemalloc.get_traced_memory()[1] / 2 ** 20
tracemalloc.stop()
some = [(i, j) for i in range(0, 80, 7) for j in range(0, 80, 7)]
check('1. a part\'s points against its 3000 corners: the same readings', got.shape == gx.shape and max(abs(got[i, j] - _point_to_polys_distance(float(gx[i, j]), float(gy[i, j]), pad.polygons[:2])) for i, j in some) < 1e-9)
check('1. ...in less than 150 MB at once', held < 150, f'{held:.0f} MB')


# ---- 2
def board(path, around):
    """a QFN-32 at (20, 20), a test pad straight out of each fourth pin; AROUND: a ground pad drawn as a frame round the board's edge, some thousand corners"""
    ids = iter(range(1, 10 ** 6))
    u = lambda: '00000000-0000-4000-8000-%012d' % next(ids)        # noqa: E731
    pins = _pins()
    nets = {k: f'S{k}' for k, *_r in pins[::4]}
    names = ['', 'GND', *nets.values()]
    net = lambda n: f'(net {names.index(n)} "{n}")' if n else ''    # noqa: E731

    def part(ref, x, y, pads, more=''):
        return (f'  (footprint "t:{ref}" (layer "F.Cu") (uuid "{u()}") (at {x:g} {y:g})\n    (property "Reference" "{ref}" (at 0 -4 0) (layer "F.SilkS") (uuid "{u()}"))\n'
                + ''.join(f'    (pad "{k}" smd rect (at {px:g} {py:g}) (size {sx:g} {sy:g}) (layers "F.Cu" "F.Mask") {net(n)} (uuid "{u()}"))\n' for k, px, py, sx, sy, n in pads) + more + '  )\n')
    its = [part('U1', 20, 20, [(k, x, y, sx, sy, nets.get(k, '')) for k, x, y, sx, sy in pins] + [(33, 0, 0, 3.0, 3.0, 'GND')])]
    for k, x, y, _sx, _sy in pins:
        if k in nets:
            out = lambda v: v + 5 * (v > BODY / 2 - 1e-6) - 5 * (v < -BODY / 2 + 1e-6)        # noqa: E731
            its.append(part(f'TP{k}', 20 + out(x), 20 + out(y), [(1, 0, 0, 0.5, 0.5, nets[k])]))
    if around:
        pts = ' '.join(f'(xy {x + 18:.4f} {y:.4f})' for x, y in frame(16.0, 1.0, 1500))
        its.append(part('J1', 2, 20, [], f'    (pad "1" smd custom (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") {net("GND")} (uuid "{u()}")\n      (options (clearance outline) (anchor rect))\n'
                                         f'      (primitives (gr_poly (pts {pts}) (width 0) (fill yes))))\n'))
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))\n'
                 '  (setup (pad_to_mask_clearance 0))\n' + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(names)) + ''.join(its)
                 + f'  (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "{u()}"))\n)\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'net_settings': {'classes': [dict(name='Default', clearance=0.15, track_width=0.15, via_diameter=0.5, via_drill=0.25)]}}, fh)


def lead_out(path):
    """the part's row in the step's summary"""
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('qfn_fanout.py'), path, '--output', path[:-10] + '_out.kicad_pcb', '--component', 'U1', '--nets', '*', '!GND', '--method', 'lattice', '--clearance', '0.15', '--width', '0.15',
                        '--via-size', '0.5', '--via-drill', '0.25', '--grid-step', '0.05', '--escalation', 'off'], capture_output=True, text=True, encoding='utf-8')
    m = re.findall(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not m:
        raise SystemExit(f'BROKEN TEST: qfn_fanout.py (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
    return json.loads(m[-1])['fanout_paths']['U1']


if BAD:
    print('     (2. is not run: with that reading it would take many GB)')
else:
    with tempfile.TemporaryDirectory() as td:
        rows = []
        for around in (False, True):
            board(os.path.join(td, f'b{around:d}.kicad_pcb'), around)
            rows.append(lead_out(os.path.join(td, f'b{around:d}.kicad_pcb')))
    check('2. every lane out, with the pad round the board as without it', all(r['path'] == 'lattice' and r['out'] == r['lanes'] == 8 for r in rows), rows)
    if resource:
        held = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss / (2 ** 20 if sys.platform == 'darwin' else 2 ** 10)
        check('2. ...in less than 700 MB', held < 700, f'{held:.0f} MB')

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
