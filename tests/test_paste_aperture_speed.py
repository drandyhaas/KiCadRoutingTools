#!/usr/bin/env python3
"""The paste-aperture association is faster and answers exactly as before.

`paste_apertures.apertures_by_net` decides, for every paste opening, which
pads' copper it overlaps. A mounting hole's paste-only pad is a custom polygon
of ~800 edges, and every pad sample went through the scalar
`check_drc._point_to_polys_distance` against all of them: most of a cold build
(two minutes on a 1500-opening board).

  B. `_pad_overlaps` answers as the pre-vector scalar test on overlapping,
     touching, disjoint and nested custom-polygon cases, both directions.
  C. the net index is also memoised on CONTENT: a replaced container or a
     fresh board object with the same geometry reuses it (same apertures, in
     the new list), and a moved pad, a changed net or a moved graphic segment
     rebuilds it.

    python3 tests/test_paste_aperture_speed.py
"""
import math
import os
import random
import sys
import types

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(REPO, 'py_router'), TESTS]

from synth import make_pad  # noqa: E402
import paste_apertures as pa  # noqa: E402
from check_drc import _pad_perimeter_points, point_to_pad_distance  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def old_overlaps(ap, pad):
    """`_pad_overlaps` as it was before the vector path."""
    ab = ap.bounds
    if pa._in_bounds(pad.global_x, pad.global_y, ab) and \
            pa.aperture_distance(pad.global_x, pad.global_y, ap) <= 1e-9:
        return True
    n = max(8, int(max(pad.size_x, pad.size_y) / 0.05) + 1)
    for (px, py) in _pad_perimeter_points(pad, n):
        if pa._in_bounds(px, py, ab) and pa.aperture_distance(px, py, ap) <= 1e-9:
            return True
    reach = ap.width / 2.0 if ap.shape_pad is None else 0.0
    pb = pa._pad_copper_bounds(pad)
    for (vx, vy) in pa._boundary_samples(ap):
        if pa._in_bounds(vx, vy, pb, reach) and \
                point_to_pad_distance(vx, vy, pad) <= reach + 1e-9:
            return True
    return False


def disc(cx, cy, r, n, rng=None, jitter=0.0):
    out = []
    for k in range(n):
        rr = r + (rng.uniform(-jitter, jitter) if rng else 0.0)
        out.append((cx + rr * math.cos(2 * math.pi * k / n), cy + rr * math.sin(2 * math.pi * k / n)))
    return out


def poly_aperture(poly):
    sp = make_pad(net_id=0, x=0.0, y=0.0, shape='custom', size_x=3.6, size_y=3.6,
                  layers=('F.Paste',), polygons=[poly])
    return pa.PasteAperture(owner_ref='H1', layer='F.Paste', source='paste_only_pad',
                            shape_pad=sp, bounds=pa._pad_bounds(sp))


def part_b():
    print('B. _pad_overlaps == the scalar test')
    big = poly_aperture(disc(0.0, 0.0, 1.6, 1000))
    ring = disc(0.0, 0.0, 1.0, 300)
    cases = [
        ('a pad across the opening', big, make_pad(1, 1.5, 0.0, size_x=0.6, size_y=0.6)),
        ('a pad touching its edge', big, make_pad(1, 1.9, 0.0, size_x=0.6, size_y=0.6)),
        ('a pad clear of it', big, make_pad(1, 2.5, 0.0, size_x=0.6, size_y=0.6)),
        ('an opening inside a big pad', big, make_pad(1, 0.0, 0.0, size_x=6.0, size_y=6.0)),
        ('a custom pad crossing the opening', big,
         make_pad(1, 1.6, 0.0, shape='custom', size_x=1.0, size_y=1.0, polygons=[disc(1.6, 0.0, 0.5, 400)])),
        ('a custom pad clear of it', big,
         make_pad(1, 3.0, 0.0, shape='custom', size_x=1.0, size_y=1.0, polygons=[disc(3.0, 0.0, 0.5, 400)])),
        ('a custom pad around the opening', big,
         make_pad(1, 0.0, 0.0, shape='custom', size_x=5.0, size_y=5.0, polygons=[disc(0.0, 0.0, 2.5, 600)])),
        ('a small opening inside a custom pad', poly_aperture(ring),
         make_pad(1, 0.0, 0.0, shape='custom', size_x=5.0, size_y=5.0, polygons=[disc(0.0, 0.0, 2.5, 600)])),
    ]
    rng = random.Random(1128)
    for k in range(60):
        x, y = rng.uniform(-2.5, 2.5), rng.uniform(-2.5, 2.5)
        s = rng.uniform(0.1, 1.2)
        if rng.random() < 0.5:
            pad = make_pad(1, x, y, size_x=s, size_y=s * rng.uniform(0.5, 2))
        else:
            pad = make_pad(1, x, y, shape='custom', size_x=2 * s, size_y=2 * s,
                           polygons=[disc(x, y, s, rng.choice([5, 64, 300]), rng, 0.05)])
        cases.append((f'random pad {k}', big, pad))
    bad = 0
    for label, ap, pad in cases:
        got, want = pa._pad_overlaps(ap, pad), old_overlaps(ap, pad)
        if not label.startswith('random'):
            check(f'{label}: {want}', got == want)
        elif got != want:
            bad += 1
    check('60 random pads agree', bad == 0, f'{bad} mismatches')


def board(aps, fps, segs):
    return types.SimpleNamespace(paste_apertures=aps, footprints=fps, segments=segs)


def part_c():
    print('C. content memo')
    from kicad_parser import Segment

    def build():
        hole = make_pad(net_id=0, x=0.0, y=0.0, shape='custom', size_x=3.2, size_y=3.2,
                        layers=('F.Paste',), polygons=[disc(0.0, 0.0, 1.6, 900)])
        ap = pa.PasteAperture(owner_ref='H1', layer='F.Paste', source='paste_only_pad',
                              shape_pad=hole, bounds=pa._pad_bounds(hole))
        p1 = make_pad(7, 1.5, 0.0, size_x=0.6, size_y=0.6, layers=('F.Cu',))
        p2 = make_pad(8, 4.0, 0.0, size_x=0.6, size_y=0.6, layers=('F.Cu',))
        fp = types.SimpleNamespace(pads=[p1, p2])
        seg = Segment(start_x=10.0, start_y=0.0, end_x=11.0, end_y=0.0, width=0.2,
                      layer='F.Cu', net_id=0, graphic=True)
        trk = Segment(start_x=20.0, start_y=0.0, end_x=21.0, end_y=0.0, width=0.2,
                      layer='F.Cu', net_id=7)
        return board([ap], {'H1': fp}, [seg, trk])

    pa._CONTENT_INDEX.clear()
    b1 = build()
    calls = [0]
    real = pa.aperture_nets

    def counting(pcb, ap):
        calls[0] += 1
        return real(pcb, ap)
    pa.aperture_nets = counting
    try:
        i1 = pa.apertures_by_net(b1)
        check('the opening concerns the overlapped pad only', sorted(i1) == [7])
        b1.segments = list(b1.segments)
        b1.paste_apertures = list(b1.paste_apertures)
        n = calls[0]
        i2 = pa.apertures_by_net(b1)
        check('a replaced container reuses the index', calls[0] == n and i2 == i1)
        b2 = build()
        i3 = pa.apertures_by_net(b2)
        check('a fresh board object reuses it, with its own apertures',
              calls[0] == n and sorted(i3) == [7] and i3[7][0] is b2.paste_apertures[0])
        b3 = build()
        b3.footprints['H1'].pads[1].global_x = 1.5
        i4 = pa.apertures_by_net(b3)
        check('a moved pad rebuilds', calls[0] == n + 1 and sorted(i4) == [7, 8])
        b4 = build()
        b4.footprints['H1'].pads[0].net_id = 9
        i5 = pa.apertures_by_net(b4)
        check('a changed net rebuilds', calls[0] == n + 2 and sorted(i5) == [9])
        b5 = build()
        b5.segments[0].start_x = 10.5
        pa.apertures_by_net(b5)
        check('a moved graphic segment rebuilds', calls[0] == n + 3)
        b6 = build()
        b6.segments.append(b6.segments.pop(0))      # a track now precedes the graphic
        b6.segments.insert(0, b6.segments.pop())
        b6.segments[1].start_x = 30.0
        pa.apertures_by_net(b6)
        check('a moved track alone does not', calls[0] == n + 3)
        b7 = build()
        b7.paste_apertures[0].shape_pad.polygons[0][0] = (1.7, 0.0)
        pa.apertures_by_net(b7)
        check('a reshaped opening rebuilds', calls[0] == n + 4)
        check('-0.0 and 0.0 key apart', pa._freeze(-0.0) != pa._freeze(0.0))
        # Mutation AFTER keying: the stored key is a frozen image, so moving a
        # pad of an already-indexed board in place, then missing the identity
        # memo (a replaced container), must rebuild, not reuse the old key.
        # (b3's moved-pad content is cached, so the right answer may come
        # from there; what matters is that it is the moved board's answer.)
        b8 = build()
        check('unmoved board: net 7 only', sorted(pa.apertures_by_net(b8)) == [7])
        b8.footprints['H1'].pads[1].global_x = 1.5
        b8.segments = list(b8.segments)
        i8 = pa.apertures_by_net(b8)
        check('an in-place pad move after keying is seen', sorted(i8) == [7, 8], str(sorted(i8)))
    finally:
        pa.aperture_nets = real


def part_d():
    """A footprint's net-tie groups are part of the content key:
    `graphic_own_pad_nets` lifts the footprint's own copper for every net of a
    tie group it touches, so two boards alike but for the tie must not share
    an index (they did: the key held only the pads)."""
    print('D. net-tie groups in the content key')
    from kicad_parser import Segment

    def build(ties):
        p1 = make_pad(7, 0.0, 0.0, num='1', ref='F', size_x=0.6, size_y=0.6, layers=('F.Cu',))
        p2 = make_pad(8, 10.0, 0.0, num='2', ref='F', size_x=0.6, size_y=0.6, layers=('F.Cu',))
        fp = types.SimpleNamespace(pads=[p1, p2], net_tie_groups=ties)
        seg = Segment(start_x=0.0, start_y=0.0, end_x=2.0, end_y=0.0, width=0.2,
                      layer='F.Cu', net_id=0, graphic=True)
        seg.owner_ref = 'F'
        sq = [(0.8, -0.2), (1.2, -0.2), (1.2, 0.2), (0.8, 0.2)]
        hole = make_pad(net_id=0, x=1.0, y=0.0, shape='custom', size_x=0.4, size_y=0.4,
                        ref='F', layers=('F.Paste',), polygons=[sq])
        ap = pa.PasteAperture(owner_ref='F', layer='F.Paste', source='paste_only_pad',
                              shape_pad=hole, bounds=pa._pad_bounds(hole))
        return board([ap], {'F': fp}, [seg])

    pa._CONTENT_INDEX.clear()
    plain = sorted(pa.apertures_by_net(build([])))
    tied = sorted(pa.apertures_by_net(build([['1', '2']])))
    pa._CONTENT_INDEX.clear()
    cold = sorted(pa.apertures_by_net(build([['1', '2']])))
    check('without the tie the opening concerns net 7 only', plain == [7], str(plain))
    check('the tie adds its partner net, cold', cold == [7, 8], str(cold))
    check('a tie-only difference does not reuse the untied index', tied == cold,
          f'{tied} vs cold {cold}')


if __name__ == '__main__':
    part_b()
    part_c()
    part_d()
    print('\nFAILED: ' + ', '.join(failures) if failures else '\nall ok')
    sys.exit(1 if failures else 0)
