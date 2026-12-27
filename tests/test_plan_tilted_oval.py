#!/usr/bin/env python3
"""The route step's plan paints an oval pad along its own tilt (py_router/plan_together.py: _paint).

  python3 tests/test_plan_tilted_oval.py

The plan's tables painted an oval pad as a capsule lying along the board's x or y axis whatever the pad's tilt
(`rect_rotation`), while a rect pad was turned by it. A key switch's pin, an oval 4.2 x 2.25 mm at 48 degrees, was
painted lying flat: the ground off its tilted ends was open to the plan, and a route the plan kept ran inside the
pad's clearance -- eleven pad-to-track violations on one board.

1. an oval tilted 45 degrees: the cells within a track's reach of its tilted ends are its net's, and the cells off the
   ends of the flat oval it used to be painted as, outside the tilted one's reach, are free;
2. the same oval untilted is painted as before (a capsule along x), cell for cell;
3. an oval longer along its own y, tilted, the same: the reach measured from the pad's own long axis.
"""
import math
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import plan_together as pt  # noqa: E402

BAD = []
N = [0]
H_, TRACK, CLR = 0.05, 0.15, 0.1
R = CLR + TRACK / 2                       # a track's centre keeps this from the pad's copper
X, Y = 10.0, 10.0
I0, J0, W, H = int(round(6.0 / H_)), int(round(6.0 / H_)), int(round(8.0 / H_)), int(round(8.0 / H_))


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def paint(sx, sy, rot):
    pad = types.SimpleNamespace(pad_type='thru_hole', shape='oval', global_x=X, global_y=Y, size_x=sx, size_y=sy,
                                rect_rotation=rot, layers=['*.Cu'], local_clearance=0.0)
    pcb = types.SimpleNamespace(nets={7: types.SimpleNamespace(pads=[pad])}, segments=[], vias=[])
    return pt._paint(pcb, {7}, ['F.Cu'], TRACK, CLR, H_, I0, J0, W, H, pads_only=True)[0]


def dist_to_capsule(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    return math.hypot(px - ax - u * vx, py - ay - u * vy)


def expected(sx, sy, rot):
    """the cells a track's centre may not stand on: nearer than the reach to the oval as it lies (its own long axis
    turned by `rot`), a nanometre's tie open"""
    c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
    d = abs(sx - sy) / 2
    ux, uy = (c, s) if sx >= sy else (-s, c)
    rad = min(sx, sy) / 2 + R
    out = np.zeros((H, W), dtype=bool)
    for j in range(H):
        for i in range(W):
            px, py = (I0 + i) * H_, (J0 + j) * H_
            out[j, i] = dist_to_capsule(px, py, X - d * ux, Y - d * uy, X + d * ux, Y + d * uy) < rad - 1e-9
    return out


SX, SY = 4.2, 2.25
tilted = paint(SX, SY, 45.0) != 0
want = expected(SX, SY, 45.0)
check('1. a 45-degree oval is painted where its copper lies (every cell)', bool((tilted == want).all()),
      f'{int((tilted != want).sum())} cell(s) differ')
# the tilted end: a cell just inside the reach past the end of the long axis, along the tilt
ex = X + (SX / 2 + R - 2 * H_) * math.cos(math.radians(45.0))
ey = Y + (SX / 2 + R - 2 * H_) * math.sin(math.radians(45.0))
ie, je = int(round(ex / H_)) - I0, int(round(ey / H_)) - J0
check('1. the cell inside the reach off its tilted end is closed', bool(tilted[je, ie]), f'({ex:.2f}, {ey:.2f})')
fx, fy = X + SX / 2 + R - 2 * H_, Y        # where the flat oval's end would be
i_f, j_f = int(round(fx / H_)) - I0, int(round(fy / H_)) - J0
check("1. the flat oval's end, out of the tilted one's reach, is free", not tilted[j_f, i_f], f'({fx:.2f}, {fy:.2f})')

flat = paint(SX, SY, 0.0) != 0
check('2. an untilted oval is a capsule along x, as before (every cell)', bool((flat == expected(SX, SY, 0.0)).all()))

tall = paint(2.25, 4.2, 30.0) != 0
want_t = expected(2.25, 4.2, 30.0)
check('3. an oval long along its own y, tilted 30 degrees, painted where it lies (every cell)',
      bool((tall == want_t).all()), f'{int((tall != want_t).sum())} cell(s) differ')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
