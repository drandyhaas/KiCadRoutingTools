#!/usr/bin/env python3
"""A square pad on the rim of a four-sided part is led away from the part, on every side of it (py_router/qfn_fanout/layout.py: analyze_pad).

  python3 tests/test_qfn_square_pads.py

A pin's way out is its pad's long axis, pointed away from the part. A square pad has none, and the tie went to the board's x: the pins of two of
the four sides were led out along their own row, into the next pad. On an array of square lands that left up to a quarter of the pins with no
escape, and the rest with a way round.

1. a part of 48 square pads, twelve a side, turned by 0, 90 and 37 degrees: every pin's way out stands on its own edge and points outward;
2. the same part with pads twice as long as wide: the long axis, as before;
3. fanned out by the real engine on a board of two layers: every pin has its escape, and none of its tracks lies on another pin's pad.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from qfn_fanout import generate_qfn_fanout                               # noqa: E402
from qfn_fanout.layout import _pad_long_axis_global, analyze_pad, analyze_qfn_layout     # noqa: E402

BAD, N = [], [0]
SIDE, PITCH, ROW = 12, 0.5, 3.5         # (pins a side, their pitch, how far the rows stand from the middle)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or not detail else f' -- {detail}'))


def pins():
    """[(number, x, y, the way its edge faces)] in the part's own frame, y down"""
    at = [(k - (SIDE - 1) / 2) * PITCH for k in range(SIDE)]
    out = [(x, y, d) for d, row in (((-1, 0), [(-ROW, v) for v in at]), ((1, 0), [(ROW, v) for v in at]), ((0, -1), [(v, -ROW) for v in at]), ((0, 1), [(v, ROW) for v in at])) for x, y in row]
    return [(k + 1, *q) for k, q in enumerate(out)]


def board(path, rot, long_):
    """a 24 x 24 mm board of two layers, the part in its middle, every pin's net with a second pad near the board's edge"""
    U = lambda: str(uuid.uuid4())                                        # noqa: E731
    P = pins()
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")', '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {n} "N{n}")' for n, *_q in P]
    ref = lambda r: f'\t\t(property "Reference" "{r}" (at 0 0 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))'       # noqa: E731
    L += [f'\t(footprint "synth:Q" (layer "F.Cu") (uuid "{U()}") (at 12 12 {rot})', ref('U1')]
    for n, x, y, d in P:
        w, h = (0.25 * long_, 0.25) if d[0] else (0.25, 0.25 * long_)
        L.append(f'\t\t(pad "{n}" smd rect (at {x} {y} {rot}) (size {w} {h}) (layers "F.Cu" "F.Mask") (net {n} "N{n}") (uuid "{U()}"))')
    L.append('\t)')
    for n, _x, _y, _d in P:
        a = 2 * math.pi * n / len(P)
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {12 + 10.5 * math.cos(a):.3f} {12 + 10.5 * math.sin(a):.3f})', ref(f'P{n}'),
              f'\t\t(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {n} "N{n}") (uuid "{U()}"))', '\t)']
    c = ((0, 0), (24, 0), (24, 24), (0, 24))
    L += [f'\t(gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))' for a, b in zip(c, c[1:] + c[:1])]
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(L + [')']) + '\n')


def read(rot, long_):
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
        board(os.path.join(td, 'b.kicad_pcb'), rot, long_)
        return parse_kicad_pcb(os.path.join(td, 'b.kicad_pcb'))


def main():
    faces = {str(n): d for n, _x, _y, d in pins()}
    for rot in (0, 90, 37):
        for long_ in (1, 2):
            fp = read(rot, long_).footprints['U1']
            lay = analyze_qfn_layout(fp)
            wrong, other = [], []
            t = math.radians(-rot)
            for p in fp.pads:
                i, (nx, ny) = analyze_pad(p, lay), faces[p.pad_number]
                g = nx * math.cos(t) - ny * math.sin(t), nx * math.sin(t) + ny * math.cos(t)
                if i.escape_direction[0] * g[0] + i.escape_direction[1] * g[1] < 0.999:
                    wrong.append(p.pad_number)
                a = _pad_long_axis_global(p)
                if abs(i.escape_direction[0] * a[0] + i.escape_direction[1] * a[1]) < 0.999:
                    other.append(p.pad_number)
            if long_ == 1:
                check(f'1. square pads, the part at {rot} degrees: every pin is led straight away from its edge', not wrong, f'{len(wrong)} of {len(fp.pads)} are not: {wrong[:6]}..')
            else:
                check(f'2. pads twice as long as wide, at {rot} degrees: led out along their long side', not wrong and not other, (wrong[:6], other[:6]))
    for rot in (0, 90):
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = read(rot, 1)
            fp = pcb.footprints['U1']
            tracks, vias, failed = generate_qfn_fanout(fp, pcb, layer='F.Cu', clearance=0.1, track_width=0.1, grid_step=0.05)
        got = {x['net_id'] for x in [*tracks, *vias]}
        on = {(a['net_id'], p.net_id) for a in tracks for p in fp.pads if p.net_id != a['net_id'] for k in range(41)
              for x, y in ((a['start'][0] + (a['end'][0] - a['start'][0]) * k / 40, a['start'][1] + (a['end'][1] - a['start'][1]) * k / 40),)
              if abs(x - p.global_x) < p.size_x / 2 and abs(y - p.global_y) < p.size_y / 2}
        check(f'3. fanned out at {rot} degrees: every pin escapes, over nobody\'s pad', not failed and len(got) == 4 * SIDE and not on, f'{len(failed)} without an escape, {len(got)} with one, over a pad {sorted(on)[:4]}')
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold')
    sys.exit(1 if BAD else 0)


if __name__ == '__main__':
    main()
