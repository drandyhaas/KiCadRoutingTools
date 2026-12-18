#!/usr/bin/env python3
"""The fanout-clearance mover screen is exact.

`_Repair._blocked_geom` screens a cap's other movers in one array pass
(`_mover_screen`) once there are `_MOVER_SCREEN_MIN` of them. The screen may
only drop a pair the scalar loop would pass over anyway, so the answer and the
`blockers` list -- contents AND order -- must equal the unscreened loop's.

The pass runs once on a small fixture to get a live `_Repair`; then random
candidate poses (on and off the quarter-turn lattice) are asked of both paths.
The second half turns per-pad floors on, so the screen must widen with
each cap's `max_floor`. Between rounds other movers are moved IN PLACE (x, y, rot assigned directly,
as `apply_pose` does; `max_floor` likewise in the second half), so a screen cache keyed on anything less than every
mover's pose would answer from stale geometry and show up here.

No kicad-cli: it runs in the suite image.
"""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _d in ('', 'py_router', 'py_placer', 'py_tools', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import parse_kicad_pcb  # noqa: E402
import placement.fanout_clearance as fc  # noqa: E402

FIXTURE = os.path.join(HERE, 'fixtures', '1067', 'u30_crop.kicad_pcb')
CLEAR = 0.1
ROTS = (0.0, 90.0, 180.0, 270.0, 0.0, 90.0, 180.0, 270.0, 45.0, 135.0)


def _live_repair():
    seen = []

    class _Grab(fc._Repair):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            seen.append(self)

    orig = fc._Repair
    fc._Repair = _Grab
    try:
        fc.repair_fanout_clearance(parse_kicad_pcb(FIXTURE), FIXTURE,
                                   clearance=CLEAR, netclass_ceiling=CLEAR)
    finally:
        fc._Repair = orig
    return seen[-1]


def _ask(st, ref, x, y, rot, threshold):
    fc._MOVER_SCREEN_MIN = threshold
    cap = st.caps[ref]
    lst = []
    with_list = st._blocked_geom(ref, cap, x, y, rot, lst)
    first = st._blocked_geom(ref, cap, x, y, rot)
    return with_list, lst, first


def main():
    saved = fc._MOVER_SCREEN_MIN
    failures = []
    try:
        st = _live_repair()
        rng = random.Random(911)
        refs = sorted(r for r in st.caps if st.cap_caps.get(r))
        if not refs:
            print('FAIL: fixture gave no cap with a mover neighbour')
            return 1
        home = {r: (st.caps[r].x, st.caps[r].y, st.caps[r].rot)
                for r in st.caps}
        n_true = n_listed = n_false = n_moved = 0
        drops = [0]
        screen = st._mover_screen

        def _counting(ref, cap, rect, bbox, movers):
            kept = screen(ref, cap, rect, bbox, movers)
            drops[0] += len(movers) - len(kept)
            return kept
        st._mover_screen = _counting
        for i in range(3000):
            if i == 1500:
                # second half: per-pad floors on, every pad pair requiring
                # the larger of the two caps' max_floor (and the clearance).
                # The screen must widen with it; max_floor is changed in
                # place below like the poses.
                st._floors = object()

                def _effs(ref, cap, oref, other):
                    req = max(st.clearance, cap.max_floor, other.max_floor)
                    return [[req] * len(other.pad_rects())
                            for _ in cap.pad_rects()]
                st._pair_effs = _effs
            if i % 10 == 0:
                # an in-place change of ONE field of a few movers, as
                # apply_pose does -- one field at a time, so a cache key
                # missing any single one of them answers stale
                kind = rng.choice(('xy', 'x', 'y', 'rot', 'floor')
                                  if i >= 1500 else ('xy', 'x', 'y', 'rot'))
                for r in rng.sample(refs, min(3, len(refs))):
                    hx, hy, _hr = home[r]
                    c = st.caps[r]
                    if kind in ('xy', 'x'):
                        c.x = hx + rng.uniform(-1.5, 1.5)
                    if kind in ('xy', 'y'):
                        c.y = hy + rng.uniform(-1.5, 1.5)
                    if kind == 'rot':
                        c.rot = rng.choice(ROTS)
                    if kind == 'floor':
                        c.max_floor = rng.choice((0.0, 0.15, 0.4, 0.8))
                    n_moved += 1
            ref = rng.choice(refs)
            hx, hy, _hr = home[ref]
            x = hx + rng.uniform(-2.0, 2.0)
            y = hy + rng.uniform(-2.0, 2.0)
            rot = rng.choice(ROTS)
            old = _ask(st, ref, x, y, rot, 10 ** 9)
            new = _ask(st, ref, x, y, rot, 1)
            if old != new:
                failures.append(f'{ref} @ ({x:.4f}, {y:.4f}, {rot}): '
                                f'old {old} != new {new}')
                if len(failures) > 5:
                    break
            if old[0]:
                n_true += 1
            elif old[1]:
                n_listed += 1
            else:
                n_false += 1
        # the comparison must have seen every kind of answer
        if not drops[0]:
            failures.append('the screen never dropped a pair: not exercised')
        if not (n_true and n_listed and n_false):
            failures.append(f'weak coverage: blocked {n_true}, movers-only '
                            f'{n_listed}, clear {n_false}')
        print(f'poses: blocked {n_true}, movers-only {n_listed}, clear '
              f'{n_false}; in-place moves {n_moved}; pairs screened out '
              f'{drops[0]}')
    finally:
        fc._MOVER_SCREEN_MIN = saved
    for f in failures:
        print('FAIL:', f)
    if failures:
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
