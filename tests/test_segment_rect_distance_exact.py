#!/usr/bin/env python3
"""A track 1 or 2 um too close to the corner of a pad is reported, as KiCad reports it (from #2285).

  python3 tests/test_segment_rect_distance_exact.py

`segment_to_rect_distance` sampled the track every 0.05 mm. A track that passes a pad's corner at a slant comes closest to it
between two samples, so the distance read up to (0.025 mm)^2 / 2d too far: about 1 um at a pad clearance of 0.2 mm, more at a
smaller one. Where the pad and the track both sit on the routing grid, a sample happens to land on the closest point; off the
grid it doesn't. #2285 counted about 15 such places on the corpus, which KiCad reported and check_drc let through.
`_segment_to_polys_distance` (custom pads) had the same fault and was made exact before; this does the same for rectangles,
rounded rectangles, ovals and circles.

1. Against shapely, over 4,000 random segments and pads, the distance agrees to 0.01 um, and the point it names on the segment
   is that far from the pad.
2. On a board, a 0.2 mm track passes the corner of each of four pads (rect, roundrect, oval, circle) off the grid, at a slant,
   at a footprint angle of 0, 30 and 45 degrees, 1 um or 2 um inside a clearance of 0.2 mm. kicad-cli 10.0.8 reports every
   one of them (actual 0.1990 mm and 0.1980 mm). check_drc reports each pad, 1.0 or 2.0 um short. Before, it missed the
   square pad's corner at 1 um at every angle, and read 15 of the other 21 corners 0.4 to 1.1 um short of what they are.
3. The same tracks at exactly the clearance are clear (as KiCad has them).
"""
import json
import math
import os
import random
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import tool                                               # noqa: E402
from check_drc import segment_to_rect_distance                           # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def against_shapely():
    from shapely.geometry import LineString, Point, box
    rnd = random.Random(1)
    worst = worst_pt = 0.0
    for k in range(4000):
        hx, hy = rnd.uniform(0.05, 2), rnd.uniform(0.05, 2)
        r = rnd.choice([0.0, 0.0, rnd.uniform(0, min(hx, hy)), min(hx, hy)])
        cx, cy = rnd.uniform(-1, 1), rnd.uniform(-1, 1)
        s = [rnd.uniform(-4, 4) for _ in range(4)]
        if k % 10 == 0:
            s[2:] = s[:2]                                    # a segment of no length
        ix, iy = max(hx - r, 0.0), max(hy - r, 0.0)
        if ix > 0 and iy > 0:
            g = box(cx - ix, cy - iy, cx + ix, cy + iy)
        elif ix + iy > 0:
            g = LineString([(cx - ix, cy - iy), (cx + ix, cy + iy)])
        else:
            g = Point(cx, cy)
        if r > 0:
            g = g.buffer(r, quad_segs=512)
        seg = LineString([s[:2], s[2:]]) if s[:2] != s[2:] else Point(s[:2])
        d, pt = segment_to_rect_distance(*s, cx, cy, hx, hy, r)
        worst = max(worst, abs(d - g.distance(seg)))
        if d > 0:
            worst_pt = max(worst_pt, abs(g.distance(Point(pt)) - d))
    check(f'the distance agrees with shapely (worst {worst * 1000:.4f} um)', worst < 1e-5)
    check(f'the point it names is that far from the pad (worst {worst_pt * 1000:.4f} um)', worst_pt < 1e-5)


HEAD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user))
(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B")
'''
TAIL = '(gr_rect (start 0 0) (end 60 60) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))\n'
# name: (shape, extra, size x, size y, the corner's circle in the pad's frame: centre x, centre y, radius)
PADS = {
    'rect': ('rect', '', 1.4, 0.8, 0.7, -0.4, 0.0),
    'roundrect': ('roundrect', '(roundrect_rratio 0.25)', 1.4, 0.8, 0.5, -0.2, 0.2),
    'oval': ('oval', '', 1.4, 0.8, 0.3, 0.0, 0.4),
    'circle': ('circle', '', 1.0, 1.0, 0.0, 0.0, 0.5),
}


def rot(x, y, a):
    """a point of a footprint at angle A (degrees, KiCad's sense) in board axes"""
    t = math.radians(a)
    return x * math.cos(t) + y * math.sin(t), -x * math.sin(t) + y * math.cos(t)


def board(short_um, a):
    out = [HEAD]
    x0 = 6.0
    for name, (shape, extra, w, h, kx, ky, kr) in PADS.items():
        cx, cy = round(x0 + 0.0123457, 7), round(30 + 0.0098765, 7)  # off any grid
        out.append(f'(footprint "t:{name}" (layer "F.Cu") (at {cx} {cy} {a}) '
                   f'(property "Reference" "U_{name}" (at 0 -3) (layer "F.SilkS"))\n'
                   f' (pad "1" smd {shape} (at 0 0 {a}) (size {w} {h}) {extra} (layers "F.Cu" "F.Mask") (net 1 "A")))\n')
        # a track at 45 degrees to the pad's axes, tangent to the corner's circle grown by clearance + half width
        dd = kr + 0.2 + 0.1 - short_um / 1000
        ux, uy = math.sqrt(0.5), -math.sqrt(0.5)
        mx, my = kx + ux * dd, ky + uy * dd
        p1, p2 = rot(mx - uy * 2, my + ux * 2, a), rot(mx + uy * 2, my - ux * 2, a)
        out.append(f'(segment (start {cx + p1[0]:.6f} {cy + p1[1]:.6f}) (end {cx + p2[0]:.6f} {cy + p2[1]:.6f}) '
                   f'(width 0.2) (layer "F.Cu") (net 2))\n')
        x0 += 12
    return ''.join(out) + TAIL


def drc(text, tmp, name):
    p = os.path.join(tmp, name + '.kicad_pcb')
    with open(p, 'w') as f:
        f.write(text)
    with open(p[:-10] + '.kicad_pro', 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.2}]}}, f)
    out = p[:-10] + '.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('check_drc.py'), p, '--clearance-margin', '0', '--quiet',
                        '--json', out], capture_output=True, text=True)
    if not os.path.exists(out):
        return None, r.stdout[-400:] + r.stderr[-400:]
    with open(out) as f:
        items = json.load(f).get('items', [])
    return {v['pad_ref'].split('.')[0][2:]: v['overlap_mm'] * 1000 for v in items if v['type'] == 'pad-segment'}, ''


def on_boards():
    with tempfile.TemporaryDirectory() as tmp:
        for a in (0, 30, 45):
            for short in (1.0, 2.0):
                got, err = drc(board(short, a), tmp, f'a{a}_s{short}')
                for name in PADS:
                    v = (got or {}).get(name)
                    check(f'{name} pad at {a} deg, track {short:g} um inside the clearance at its corner: reported {short:g} um short',
                          v is not None and abs(v - short) < 0.01, f'got {v} {err}')
            got, err = drc(board(-0.01, a), tmp, f'a{a}_clear')
            check(f'pads at {a} deg, tracks 0.01 um clear of the clearance: nothing reported', got == {}, f'got {got} {err}')


def main():
    against_shapely()
    on_boards()
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks pass')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
