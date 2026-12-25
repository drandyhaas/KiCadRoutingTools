#!/usr/bin/env python3
"""A lattice reads the board's own tracks where they are, and as a loop over every point would (awx/lattice_array.py:
Array.read_tracks; awx/lattice_ends.py: prepare).

  python3 tests/test_622_lattice_near_tracks.py

prepare asked every track of the board against every point of a part's lattice: 1500 tracks and the lattice of one
fine-pitch part took 22 s of its fan-out, each time a lattice was laid. Each track is asked of the points within its reach
alone now, all at once.

Three lattices -- a ball array's, a ball array's with two lines between its balls, a part's with pins in rows -- under 90
tracks at every angle, of three widths, on four layers and on a fifth the lanes do not use, some with points of the lattice
standing on the very bar a lane's track or a via must keep:
1. few points are asked: some a track, not the lattice's every one;
2. the points open to a lane, the steps closed, the via sites open and those left to one net are those of the plain loop,
   which stands here, one by one;
3. ...and the steps are closed in the loop's own order (what a later choice between equals hangs on);
4. the tracks close something of each kind on each lattice (the test compares no two empty things).
"""
import contextlib
import io
import math
import os
import random
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router', 'rust_router')]
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

RULES = {'clearance': 0.09, 'track': 0.1, 'via_size': 0.4, 'via_drill': 0.2, 'fan_track': 0.1, 'hole_to_hole': 0.25, 'grid': 0.025}
_rules.install(_rules.Rules(clearance=0.09, track=0.1, via_size=0.4, via_drill=0.2, fan_track=0.1, hole_to_hole=0.25, source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']               # (the board has a fifth, In3.Cu, no lane goes on)
CU = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'B.Cu']
BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def tracks(box):
    """90 tracks about the part's `box`: at every angle; then along its lines, their edges on the bar a point of the
    lattice must keep from a lane's track (0.05 + 0.09) or a via (0.2 + 0.09), to the last digit and a hair either side"""
    rnd, out = random.Random(7), []
    x0, y0, x1, y1 = box
    for i in range(60):
        x, y, a, d = rnd.uniform(x0 - 1, x1 + 1), rnd.uniform(y0 - 1, y1 + 1), rnd.uniform(0, math.pi), rnd.uniform(0.0, 3.0)
        out.append(((x, y), (x + d * math.cos(a), y + d * math.sin(a)), (0.09, 0.15, 0.3)[i % 3], CU[i % 5]))
    for i in range(30):
        off = (0.14 if i % 2 else 0.29) + 0.05 + (-1e-6, 0.0, 1e-9)[i % 3]
        y = 10.0 + 0.4 * (i % 7) + off
        out.append(((x0 + 0.1 * i, y), (x0 + 0.1 * i + 1.7, y), 0.1, CU[i % 5]))
    return out


def board(pitch, box):
    """a ball array U1, 8 by 8 at (10, 10), and a two-row part J1, 2 by 16 at 0.5 mm, about (30, 13); `box`'s part
    under the tracks"""
    pads = {f'U1_{i}': (10 + (i % 8) * pitch, 10 + (i // 8) * pitch, 'circle', 0.4, 0.4, 'U1', i + 1) for i in range(64)}
    pads.update({f'J1_{i}': (28.8 if i % 2 else 31.2, 9.25 + (i // 2) * 0.5, 'rect', 1.2, 0.3, 'J1', i + 1) for i in range(32)})
    num = {nm: i + 1 for i, nm in enumerate(['AUX', *pads])}
    fps = ''
    for ref, cx, cy in (('U1', 10, 10), ('J1', 30, 13)):
        rows = '\n'.join(f'    (pad "{n}" smd {sh} (at {x - cx:.4f} {y - cy:.4f}) (size {w} {h}) (layers "F.Cu" "F.Mask") '
                         f'(net {num[nm]} "{nm}"))' for nm, (x, y, sh, w, h, r, n) in pads.items() if r == ref)
        fps += (f'  (footprint "t:{ref}" (layer "F.Cu") (at {cx} {cy})\n'
                f'    (property "Reference" "{ref}" (at 0 -8) (layer "F.SilkS"))\n{rows}\n  )\n')
    segs = ''.join(f'  (segment (start {a[0]!r} {a[1]!r}) (end {b[0]!r} {b[1]!r}) (width {w}) (layer "{la}") (net {num["AUX"]}) '
                   f'(uuid "s{i}"))\n' for i, (a, b, w, la) in enumerate(tracks(box)))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (3 "In3.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
{fps}{segs}  (gr_rect (start 0 0) (end 42 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def plain(self, tracks_, rules):
    """the loop: every track against every point, then every step round it"""
    trk, clr, via = rules['fan_track'], rules['clearance'], rules['via_size']
    for s in tracks_:
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        for i in range(self.ni):
            for j in range(self.nj):
                dq = FL.seg_dist(self.xy((i, j)), a, b) - s.width / 2
                if s.layer in self.free and dq < trk / 2 + clr - 1e-6:
                    self.free[s.layer].discard((i, j))
                if dq < via / 2 + clr - 1e-6:
                    self.site_ok.discard((i, j))
                    self.site_nets.pop((i, j), None)
        if s.layer not in self.cut:
            continue
        thr = s.width / 2 + trk / 2 + clr - 1e-6
        i0, i1 = self.span(0, min(a[0], b[0]) - thr, max(a[0], b[0]) + thr, self.m)
        j0, j1 = self.span(1, min(a[1], b[1]) - thr, max(a[1], b[1]) + thr, self.m)
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                for di, dj in ((1, 0), (0, 1), (self.m, self.m), (self.m, -self.m)):
                    p, q = (i, j), (i + di, j + dj)
                    if not (0 <= q[0] < self.ni and 0 <= q[1] < self.nj) or (p, q) in self.cut[s.layer]:
                        continue
                    if min(FL.seg_dist(self.xy(p), a, b), FL.seg_dist(self.xy(q), a, b)) <= s.width / 2 + 1e-9:
                        continue
                    if FL.seg_gap(self.xy(p), self.xy(q), a, b) < thr:
                        self.cut[s.layer].add((p, q))
                        self.cut[s.layer].add((q, p))


class Told(set):
    """a set that keeps what is added, in turn"""

    def __init__(self, *a):
        super().__init__(*a)
        self.told = []

    def add(self, x):
        self.told.append(x)
        super().add(x)


def lattice(pcb, ref, read=None):
    """`ref`'s lattice, prepared -- its tracks read by `read` where given: (the lattice, how many points prepare asked
    the place of, the steps it closed in turn)"""
    with contextlib.redirect_stdout(io.StringIO()):
        R = (RE.RowArray(pcb, ref, LAYERS, RULES, (20.0, 13.0), searched=True) if ref == 'J1'
             else RE.Array(pcb, ref, LAYERS, RULES, (30.0, 13.0)))
        R.cut = {la: Told(v) for la, v in R.cut.items()}
        cls, asked = type(R), [0]
        at, own = cls.xy, RE.Array.__dict__.get('read_tracks')

        def xy(self, n):
            asked[0] += 1
            return at(self, n)
        try:
            if read is not None:
                RE.Array.read_tracks = read
            cls.xy = xy
            FL.prepare(R, pcb, LAYERS, RULES, set(), set(), 1.0)
        finally:
            cls.xy = at
            if read is not None:
                RE.Array.read_tracks = own
    return R, asked[0], {la: v.told for la, v in R.cut.items()}


for what, ref, pitch, box in (('a ball array', 'U1', 0.8, (10, 10, 15.6, 15.6)),
                              ('...two lines between its balls', 'U1', 1.0, (10, 10, 17, 17)),
                              ('a part with pins in rows', 'J1', 0.8, (28, 9, 32, 17))):
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(board(pitch, box))
        pcb = parse_kicad_pcb(path)
    R, asked, order = lattice(pcb, ref)
    segs, pcb.segments = pcb.segments, []
    E, asked0, _order = lattice(pcb, ref)
    pcb.segments, n = segs, len(segs)
    if what.startswith('...'):
        check(f'({what}: the lattice is the finer one)', R.m == 2, R.m)
    check(f'1. {what}, {R.ni} by {R.nj}: {n} tracks ask for the place of some points, not of every one each',
          asked - asked0 < R.ni + R.nj + 8 * n < R.ni * R.nj * n / 20, asked - asked0)
    if 'read_tracks' not in RE.Array.__dict__:
        check('2. ...by one reading of the tracks, Array.read_tracks', False, 'there is none')
        continue
    P, _asked, order_p = lattice(pcb, ref, plain)
    check('2. ...the points open to a lane are the loop\'s, layer by layer', R.free == P.free,
          {la: len(R.free[la] ^ P.free[la]) for la in R.free})
    check('2. ...the steps closed', R.cut == P.cut, {la: len(R.cut[la] ^ P.cut[la]) for la in R.cut})
    check('2. ...the via sites open, and those left to one net', (R.site_ok, R.site_nets) == (P.site_ok, P.site_nets),
          len(R.site_ok ^ P.site_ok))
    check('3. ...and the steps closed in its order', order == order_p)
    pcb.segments = [s for s in segs if s.layer == 'In3.Cu']
    I, _asked, _order = lattice(pcb, ref)
    check('4. ...they close points, steps and via sites, and one on a layer no lane goes on via sites alone',
          all(len(R.free[la]) < len(E.free[la]) and len(R.cut[la]) > len(E.cut[la]) for la in LAYERS)
          and len(I.site_ok) < len(E.site_ok) and (I.free, I.cut) == (E.free, E.cut))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
