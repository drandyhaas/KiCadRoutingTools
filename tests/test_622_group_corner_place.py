#!/usr/bin/env python3
"""An end beside a part's corner has the same place on the walk round a group of parts, however the board is turned (awx/whole_frame.py: Group._mouth_place).

  python3 tests/test_622_group_corner_place.py

The lanes to several parts are ordered along a walk round all of them. Between two parts it goes straight across, over a POCKET's MOUTH, and an end that
stands at the mouth has its place there by its place on its own part's wall. An end beside the part's corner -- on the side turned to the source, its stub's
line meeting the mouth -- has that corner, where the mouth begins, for its wall's point: none of the wall lies between the two. By the last digit it stood
just BEFORE the mouth's beginning, a whole ring on, and was given the place behind all the part's other ends. Which of the two came out hung on the way the
board was turned: the search of the ends read seven lanes of one part behind three others on the same layer, the lanes' frame, the board turned over for it,
before them -- crossings nobody had counted, in a plan that was whole.

1. three parts, the board as it is and turned over top to bottom, and the same with every x and y a little moved: each end beside a corner has one place in all;
2. ...and an end beside a corner stands at that corner, or nearer to it than any end along the part's wall;
3. an end on the side of an array turned from the source stands behind those of its other sides, whichever way round is nearer (lattice_ends.RoundWays.part): read
   as come to straight under the array, from the front, it stood among the front's, and the lanes' route, which lays it round, had it cross them;
4. the order behind one array is cut where the lanes' frame cuts it (RoundWays.cut_of), however the array stands to the source: a lane that ends on the side
   turned away, at its middle to the hair or beside it, goes round the same way in both.
"""
import math
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import whole_frame as wf  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def group(parts, dx, dy, over):
    """the walk round `parts` {name: its pads' box}, moved by (dx, dy), turned over top to bottom where `over`"""
    y_ = (lambda y: -(y + dy)) if over else (lambda y: y + dy)

    def pad(ref, x, y):
        return types.SimpleNamespace(component_ref=ref, global_x=x + dx, global_y=y_(y), size_x=0.3, size_y=0.3, pad_type='smd', drill=0, layers=['F.Cu'], net_id=0)
    fps = {r: types.SimpleNamespace(pads=[pad(r, x, y) for x in (b[0] + 0.15, b[2] - 0.15) for y in (b[1] + 0.15, b[3] - 0.15)]) for r, b in parts.items()}
    return wf.Group(types.SimpleNamespace(footprints=fps), list(parts), (dx, y_(0.0))), (lambda q: (q[0] + dx, y_(q[1]))), (lambda v: (v[0], -v[1] if over else v[1]))


# two parts one above the other, the lower one set back a little, and a small one before them: the source at (0, 0), far to the left
PARTS = {'A': (62.0, -8.1, 68.8, -1.3), 'B': (62.9, 9.97, 68.9, 15.97), 'C': (54.66, 18.4, 59.41, 23.14)}
worst, off, n = 0.0, [], 0
for k in range(12):
    dx, dy = 0.0137 * k, 0.0211 * k
    (G, at, to), (H, bt, uo) = group(PARTS, dx, dy, False), group(PARTS, dx, dy, True)
    for ref, (x0, y0, x1, y1) in PARTS.items():
        for cx, cy, sx, sy in ((x0, y0, -1, -1), (x0, y1, -1, 1), (x1, y0, 1, -1), (x1, y1, 1, 1)):
            # (ends a stub off the part's two sides at the corner, the stub square to its side -- and a pin's of the row past the corner's own pad)
            for q, d in (((cx + sx * 1.6, cy - sy * 0.3), (sx, 0)), ((cx + sx * 1.6, cy + sy * 1.2), (sx, 0)), ((cx - sx * 0.6, cy + sy * 1.6), (0, sy)),
                         ((cx - sx * 0.001, cy + sy * 0.75), (0, sy))):
                a = G.options(at(q), to(d), ref, 'F.Cu', True)[0]
                b = H.options(bt(q), uo(d), ref, 'F.Cu', True)[0]
                pa, pb = G.pt(a[1]), H.pt(b[1])
                gap = math.dist(pa, (pb[0], -pb[1]))
                n += 1
                if a[0] == b[0] and gap > worst:
                    worst = gap
                if a[0] == b[0] == 'on' and math.dist(pa, at((cx, cy))) > math.dist(at(q), at((cx, cy))) + 1e-6:
                    off.append((ref, q, round(math.dist(pa, at((cx, cy))), 3)))
check(f'1. {n} ends beside corners: each at one place, the board as it is and turned over', worst < 1e-3, f'{worst:.3f} mm apart')
check('2. ...none farther along the walk from its corner than it stands off it', not off, off[:4])

import lattice_ends as FL  # noqa: E402

G, at, to = group({'A': (20.0, -5.0, 30.0, 5.0)}, 0.0, 0.0, False)
RW = types.SimpleNamespace(dst={}, G=G, k=0, cut=(G.f1 + ((G.f0 - G.f1) % G.L) / 2) % G.L, frame=lambda q: q, turned=FL.RoundWays.turned)
face = lambda v: next(f for f, n_ in FL.NRMV.items() if n_ == v)         # noqa: E731
B = types.SimpleNamespace(ref='A', xy=lambda p: p[0], face=lambda p: face(p[1]))
place = lambda q, v: FL.RoundWays.part(RW, B, (q, v), 'F.Cu', True)[:2]            # noqa: E731
near, side_, far = place((19.0, -2.0), (-1, 0)), place((25.0, -6.0), (0, -1)), [place((31.0, y), (1, 0)) for y in (-3.0, 3.0)]
up = 1 if side_[0] > near[0] else -1
check('3. an end on an array\'s far side: behind its side\'s and its front\'s on the way round it', near[1] == 0 and side_[1] and all(f[1] for f in far)
      and up * far[0][0] > up * side_[0] and (far[0][0] - near[0]) * (far[1][0] - near[0]) < 0, (near, side_, far))

# 4. one array straight across from the source and on the slant, its ends along the far side; the frame's reading: whole_frame.ring_side at the plan's dest_cut
import lattice_ends as FL  # noqa: E402
import whole_ends as we  # noqa: E402
off = []
for dy in (0.0, 3.0, 9.0, -9.0, 14.0):
    def pad_(ref, x, y):
        return types.SimpleNamespace(component_ref=ref, global_x=x, global_y=y, size_x=0.3, size_y=0.3, pad_type='smd', drill=0, layers=['F.Cu'], net_id=0)
    fps = {'S': types.SimpleNamespace(pads=[pad_('S', 0.8 * i, 0.8 * j) for i in range(8) for j in range(8)]),
           'D': types.SimpleNamespace(pads=[pad_('D', 14.0 + 0.8 * i, dy + 0.8 * j) for i in range(6) for j in range(8)])}
    pcb = types.SimpleNamespace(footprints=fps)
    G = wf.Group(pcb, ['D'], (2.8, 2.8))
    db = wf.box_of(pcb, 'D')
    told = (db[1] + db[3]) / 2 + we.SRC_TIE
    c = FL.RoundWays.cut_of(G, pcb, 'S')
    for q in [(db[2] + 0.4, db[1] + 0.2 * k) for k in range(29)] + [(db[2] + 0.4, (db[1] + db[3]) / 2)]:
        if G.side(G.s(q), c) != wf.ring_side(q, db, told):
            off.append((dy, q, G.side(G.s(q), c), wf.ring_side(q, db, told)))
check('4. behind one array the order is cut where the lanes\' frame cuts it, at any slant', not off, off[:4])
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
