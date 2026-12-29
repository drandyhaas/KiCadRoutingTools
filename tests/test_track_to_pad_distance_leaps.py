#!/usr/bin/env python3
"""How near a track comes to a pad's rectangle is found without looking at every place on it (check_drc.segment_to_rect_distance).

It used to be the least over places 0.05 mm apart along the track, and then
the same with stretches that could not be nearer passed over. It is now
exact. Against the walk over every place it is never farther, and nearer only
by what the walk can miss between two places s apart: sqrt(d^2 + (s/2)^2) - d.

  1. 30,000 tracks of 0 to 40 mm, in any direction and along the axes, on and
     off the grid, past rectangles, ovals and round corners: never farther
     than the walk over every place, nearer by no more than it can miss, and
     the place given is on the track at the distance given
  2. a long track past a pad looks at few of them

    python3 tests/test_track_to_pad_distance_leaps.py
"""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import check_drc                                                 # noqa: E402
from check_drc import point_to_rect_distance, segment_to_rect_distance  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def every_place(x1, y1, x2, y2, *rect):
    """the least distance and the first place that has it, each place looked at"""
    n = max(10, int(math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2) / 0.05))
    least, at = float('inf'), (x1, y1)
    for i in range(n + 1):
        p = x1 + i / n * (x2 - x1), y1 + i / n * (y2 - y1)
        d = point_to_rect_distance(*p, *rect)
        if d < least:
            least, at = d, p
    return least, at


def main():
    r, other = random.Random(11), []
    for _ in range(30000):
        hx, hy = (r.choice((.1, .15, .25, .3, .5, .8, 1.2, 3.0)) for _k in range(2))
        corner = r.choice((0.0, min(hx, hy), min(hx, hy) * r.random()))
        x, y, mm = r.uniform(-9, 9), r.uniform(-9, 9), r.choice((0.0, .01, .3, 1, 4, 12, 40))
        a = math.radians(r.choice((0, 45, 90, 135, r.uniform(0, 180))))
        track = x, y, x + mm * math.cos(a), y + mm * math.sin(a)
        if r.random() < .3:                                      # (on a grid: ties and places on an edge)
            track = round(x, 1), round(y, 1), round(x, 1) + round(mm, 1), round(y, 1)
        case = *track, 0.0, 0.0, hx, hy, corner
        d, at = segment_to_rect_distance(*case)
        walk, _ = every_place(*case)
        n = max(10, int(math.sqrt((track[2] - track[0]) ** 2 + (track[3] - track[1]) ** 2) / 0.05))
        half = math.hypot(track[2] - track[0], track[3] - track[1]) / n / 2
        miss = math.sqrt(d * d + half * half) - d
        on = abs((at[0] - track[0]) * (track[3] - track[1]) - (at[1] - track[1]) * (track[2] - track[0])) < 1e-9 and \
            min(track[0], track[2]) - 1e-9 <= at[0] <= max(track[0], track[2]) + 1e-9 and \
            min(track[1], track[3]) - 1e-9 <= at[1] <= max(track[1], track[3]) + 1e-9
        if not (d <= walk + 1e-12 and walk - d <= miss + 1e-9 and on
                and abs(point_to_rect_distance(*at, *case[4:]) - d) < 1e-9):
            other.append((case, (d, at), walk))
    check('1. 30,000 tracks: never farther than the walk over every place, nearer by no more than it can miss, at a place on the track', not other, other[:2])

    class Counted:
        """math, its square roots counted: one for each place looked at off the pad"""
        n = 0

        def __getattr__(self, name):
            return getattr(math, name)

        def sqrt(self, v):
            Counted.n += 1
            return math.sqrt(v)
    was = check_drc.math
    try:
        check_drc.math = Counted()
        segment_to_rect_distance(-20.0, 1.3, 20.0, 1.3, 0.0, 0.0, 0.5, 0.5)
        segment_to_rect_distance(-14.0, -13.0, 14.0, 15.0, 0.0, 0.0, 0.5, 0.5, 0.5)
    finally:
        check_drc.math = was
    check('2. two tracks of 40 mm past a pad: fewer than 120 of their 1,590 places looked at', Counted.n < 120, Counted.n)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
