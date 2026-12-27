#!/usr/bin/env python3
"""The destination's cut anywhere round it -- WINDING (whole_frame.perim_c / ring_side).

  python3 tests/test_622_wind_cut.py

A cut on the destination's far face is the whole frame's own, and a cut anywhere else sends the berths past it round
the other side. On a 10 x 10 box, berths on every face, this pins:

1. a far-face cut (its y, or ('E', y)) unrolls every berth exactly as perim_d always has, and puts each on the ring it
   always has -- the far face's split at the cut, the north and south faces on their own, the facing face on none;
2. a cut on the south face sends the far face's berths and the south face's east of it round the NORTH, and the
   south face's west of it round the south; a cut on the north face the mirror of that;
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import whole_frame as wf  # noqa: E402

DB = (0.0, 0.0, 10.0, 10.0)
# (y down: north is y = 0) the far face's two berths, two on the north face, one on the facing face, two on the south
B = {'E_n': (10.0, 2.0), 'E_s': (10.0, 8.0), 'N_w': (3.0, 0.0), 'N_e': (7.0, 0.0), 'W': (0.0, 5.0),
     'S_w': (3.0, 10.0), 'S_e': (7.0, 10.0)}
fails = []


def check(ok, what):
    print(('PASS' if ok else 'FAIL') + ': ' + what)
    if not ok:
        fails.append(what)


# 1. the far face's cut, as it always was
for c in (5.0, ('E', 5.0)):
    check(all(wf.perim_c(p, DB, c) == wf.perim_d(p, DB, 5.0) for p in B.values()),
          f'a far-face cut {c!r} unrolls every berth as perim_d does')
    want = {'E_n': 'N', 'E_s': 'S', 'N_w': 'N', 'N_e': 'N', 'W': None, 'S_w': 'S', 'S_e': 'S'}
    got = {k: wf.ring_side(p, DB, c) for k, p in B.items()}
    check(got == want, f'a far-face cut {c!r} puts each berth on its ring as always: {got}')
    check(wf.far_cut(c), f'{c!r} is a far-face cut')

# 2. a cut on the south face, and on the north face
got = {k: wf.ring_side(p, DB, ('S', 5.0)) for k, p in B.items()}
check(got == {'E_n': 'N', 'E_s': 'N', 'N_w': 'N', 'N_e': 'N', 'W': None, 'S_w': 'S', 'S_e': 'N'},
      f'a cut on the south face at x 5: the far face and the south face east of it round the north: {got}')
got = {k: wf.ring_side(p, DB, ('N', 5.0)) for k, p in B.items()}
check(got == {'E_n': 'S', 'E_s': 'S', 'N_w': 'N', 'N_e': 'S', 'W': None, 'S_w': 'S', 'S_e': 'S'},
      f'a cut on the north face at x 5: the far face and the north face east of it round the south: {got}')
check(not wf.far_cut(('S', 5.0)) and not wf.far_cut(('N', 5.0)), 'a north or south cut is no far-face cut')
# (unrolled north first from the cut: the berths past a south cut come first, round the north)
u = {k: wf.perim_c(p, DB, ('S', 5.0)) for k, p in B.items()}
check(u['S_e'] < u['E_s'] < u['E_n'] < u['N_e'] < u['N_w'] < u['W'] < u['S_w'],
      f'a south cut unrolls the berths from it round the north: {sorted(u, key=u.get)}')

print(f'\n{"FAIL" if fails else "PASS"}: winding cut, {len(fails)} failure(s)')
sys.exit(1 if fails else 0)
