#!/usr/bin/env python3
"""The blocked-start diagnosis hands the Rust scan only the copper that can
reach the blocked cells, and names the same blockers with the same counts.

`_identify_blocking_obstacles` gave `grid_router.identify_blocking_obstacles`
every foreign segment, via and pad of the board for a frontier a few cells
wide; the scan walks each row's grid line. `_near_blocked_masks` drops the
rows whose reach misses the box of the blocked cells.

Checks, on random boards (segments of every slope and length, vias, pads
with their own reach, blocked cells on several layers, some at the exact
reach of a row and one past it):
  1. the scan's counts over the masked rows equal its counts over all rows,
     for copper and for pads, on every trial;
  2. the mask does drop rows (the check is not the identity);
  3. a row exactly at its reach from a blocked cell is kept and counted, and
     one cell further is not counted;
  4. with nothing blocked, nothing is dropped.

    python3 tests/test_blocking_scan_prefilter.py
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

import grid_router  # noqa: E402
from single_ended_routing import _near_blocked_masks  # noqa: E402

fails = []
LAYERS = 4
NO_S = np.empty((0, 6), dtype=np.int64)
NO_V = np.empty((0, 3), dtype=np.int64)
NO_P = np.empty((0, 6), dtype=np.int64)


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def scan(blocked, segs, vias, pads, e, ve):
    return (dict(grid_router.identify_blocking_obstacles(blocked, segs, vias, NO_P, e, ve, LAYERS)),
            dict(grid_router.identify_blocking_obstacles(blocked, NO_S, NO_V, pads, e, ve, LAYERS)))


def masked(blocked, segs, vias, pads, e, ve):
    ms, mv, mp = _near_blocked_masks(blocked, segs, vias, pads, e, ve)
    return scan(blocked, segs[ms], vias[mv], pads[mp], e, ve), (ms, mv, mp)


rng = np.random.default_rng(20781)
same, dropped, kept_any = True, 0, 0
for trial in range(300):
    e, ve = int(rng.integers(1, 5)), int(rng.integers(1, 7))
    n = 400
    a = rng.integers(0, 300, size=(n, 2))
    d = rng.integers(-40, 41, size=(n, 2))
    d[rng.random(n) < 0.2] = 0                     # some zero-length tracks
    segs = np.column_stack([a, a + d, rng.integers(0, LAYERS, n),
                            rng.integers(1, 30, n)]).astype(np.int64)
    vias = np.column_stack([rng.integers(0, 300, size=(150, 2)),
                            rng.integers(1, 30, 150)]).astype(np.int64)
    pads = np.column_stack([rng.integers(0, 300, size=(150, 2)),
                            rng.integers(1, 9, size=(150, 2)),
                            rng.integers(1, 30, 150),
                            rng.integers(0, 1 << LAYERS, 150)]).astype(np.int64)
    # a small frontier, as a blocked start is, placed so that some rows sit
    # at exactly their reach from it
    c = rng.integers(20, 280, size=2)
    k = int(rng.integers(1, 12))
    blocked = np.column_stack([c + rng.integers(-3, 4, size=(k, 2)),
                               rng.integers(0, LAYERS, k)]).astype(np.int64)
    segs[0] = (blocked[0, 0] + e, blocked[0, 1] - 30, blocked[0, 0] + e,
               blocked[0, 1] + 30, blocked[0, 2], 31)
    vias[0] = (blocked[0, 0] - ve, blocked[0, 1] + ve, 32)
    pads[0] = (blocked[0, 0] + 5, blocked[0, 1] - 2, 5, 2, 33, 1 << int(blocked[0, 2]))
    full = scan(blocked, segs, vias, pads, e, ve)
    got, (ms, mv, mp) = masked(blocked, segs, vias, pads, e, ve)
    if got != full:
        same = False
        print(f'  trial {trial}: {got} != {full}')
        break
    dropped += int((~ms).sum() + (~mv).sum() + (~mp).sum())
    kept_any += int(bool(full[0] or full[1]))
ok('1: masked rows give the scan the same counts, copper and pads', same)
ok('2: the mask drops rows, and the trials do find blockers',
   dropped > 100000 and kept_any > 250, f'{dropped} rows dropped, {kept_any}/300 trials with blockers')

blocked = np.array([[100, 100, 1]], dtype=np.int64)
e, ve = 3, 5
segs = np.array([[103, 60, 103, 140, 1, 7],      # at its reach in x
                 [104, 60, 104, 140, 1, 8],      # one cell past it
                 [60, 97, 99, 97, 1, 9],         # ends one short in x, at reach in y
                 [60, 96, 140, 96, 1, 10]], dtype=np.int64)
vias = np.array([[105, 95, 11], [106, 100, 12]], dtype=np.int64)
pads = np.array([[110, 100, 10, 1, 13, 2], [111, 100, 10, 1, 14, 2],
                 [100, 100, 1, 1, 15, 1]], dtype=np.int64)   # last: wrong layer
(cu, pd), (ms, mv, mp) = masked(blocked, segs, vias, pads, e, ve)
ok('3a: rows at exactly their reach are kept and counted',
   cu == {7: 1, 9: 1, 11: 1} and pd == {13: 1}, f'{cu} {pd}')
ok('3b: ...and agree with the scan over every row',
   (cu, pd) == scan(blocked, segs, vias, pads, e, ve))
ok('3c: the rows one cell past their reach are the ones left out',
   ms.tolist() == [True, False, True, False] and mv.tolist() == [True, False]
   and mp.tolist() == [True, False, True], f'{ms} {mv} {mp}')

none = np.empty((0, 3), dtype=np.int64)
ms, mv, mp = _near_blocked_masks(none, segs, vias, pads, e, ve)
ok('4: nothing blocked, nothing dropped', ms.all() and mv.all() and mp.all())

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
