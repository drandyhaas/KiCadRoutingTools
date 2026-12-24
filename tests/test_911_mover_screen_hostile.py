#!/usr/bin/env python3
"""The fanout-clearance mover screen stays exact AT its thresholds.

test_911_mover_screen_exact draws poses at random, so it almost never lands a
candidate exactly where the screen's lower bound equals the scalar's own
threshold. This test aims there: for a random cap and one of its movers it
solves the candidate x (or y) that puts

- the cap rect's axis gap to the mover's rect at the clearance, at
  clearance - base - EPS (the first gate's edge) for a pair given a positive
  baseline, and at 0;
- the cap's pad bbox gap to the mover's pad bbox at the clearance and at
  the pair's floor-widened screen;

then walks a few ulps either side, on and off the quarter-turn lattice, with
positive baselines on some pairs and some movers held. Both paths (screen at
threshold 1, scalar loop at 10**9) must give the same answer and the same
`blockers` list in the same order.

No kicad-cli: it runs in the suite image.
"""
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _d in ('', 'py_router', 'py_placer', 'py_tools', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

import placement.fanout_clearance as fc  # noqa: E402
from test_911_mover_screen_exact import _live_repair, _ask  # noqa: E402

ROTS = (0.0, 90.0, 180.0, 270.0, 45.0, 30.0, 1e-9)


def _ulps(v, k):
    for _ in range(abs(k)):
        v = math.nextafter(v, math.inf if k > 0 else -math.inf)
    return v


def main():
    saved = fc._MOVER_SCREEN_MIN
    failures = []
    try:
        st = _live_repair()
        rng = random.Random(9111)
        refs = sorted(r for r in st.caps if st.cap_caps.get(r))
        if not refs:
            print('FAIL: fixture gave no cap with a mover neighbour')
            return 1
        # positive baselines on a third of the pairs, set before any screen
        # cache is built (the baselines are an __init__-time input)
        st.__dict__.pop('_mover_screen_cache', None)
        for r in refs:
            for o in st.cap_caps[r]:
                if rng.random() < 0.33:
                    st.base_cap[frozenset((r, o))] = rng.choice((0.01, 0.05, st.clearance / 2))
        st.held = set(rng.sample(sorted(st.caps), max(1, len(st.caps) // 5)))
        home = {r: (st.caps[r].x, st.caps[r].y, st.caps[r].rot) for r in st.caps}
        n = n_true = n_listed = n_false = 0
        for i in range(2400):
            if i == 1200:
                st._floors = object()

                def _effs(ref, cap, oref, other):
                    req = max(st.clearance, cap.max_floor, other.max_floor)
                    return [[req] * len(other.pad_rects()) for _ in cap.pad_rects()]
                st._pair_effs = _effs
                for r in st.caps:
                    st.caps[r].max_floor = rng.choice((0.0, 0.15, 0.4))
            ref = rng.choice(refs)
            cap = st.caps[ref]
            oref = rng.choice(st.cap_caps[ref])
            other = st.caps[oref]
            hx, hy, _ = home[ref]
            rot = rng.choice(ROTS)
            y = hy + rng.uniform(-0.5, 0.5)
            x = hx + rng.uniform(-0.5, 0.5)
            base = st.base_cap.get(frozenset((ref, oref)), 0.0)
            screen = st.clearance if st._floors is None else max(
                st.clearance, cap.max_floor, other.max_floor)
            which = rng.choice(('rect', 'bbox'))
            if which == 'rect':
                a, b = cap.rect(x, y, rot), other.rect()
                target = rng.choice((st.clearance, st.clearance - base - fc.EPS, 0.0))
            else:
                a, b = cap.pad_bbox(x, y, rot), other.pad_bbox()
                target = rng.choice((st.clearance, screen, screen - 2 * fc.EPS,
                                     screen - 10 * fc.EPS))
            axis = rng.choice((0, 1))
            side = rng.choice((1, -1))
            if side > 0:        # cap to the right of / above the mover
                shift = (b[2 + axis] + target) - a[axis]
            else:
                shift = (b[axis] - target) - a[2 + axis]
            if axis == 0:
                x0, y0 = x + shift, y
            else:
                x0, y0 = x, y + shift
            for k in (-3, -1, 0, 1, 3):
                xx = _ulps(x0, k) if axis == 0 else x0
                yy = _ulps(y0, k) if axis == 1 else y0
                old = _ask(st, ref, xx, yy, rot, 10 ** 9)
                new = _ask(st, ref, xx, yy, rot, 1)
                n += 1
                if old != new:
                    failures.append(f'{ref}/{oref} {which} @ ({xx!r}, {yy!r}, {rot}): '
                                    f'old {old} != new {new}')
                if old[0]:
                    n_true += 1
                elif old[1]:
                    n_listed += 1
                else:
                    n_false += 1
            if len(failures) > 5:
                break
        if not (n_true and n_listed and n_false):
            failures.append(f'weak coverage: blocked {n_true}, movers-only '
                            f'{n_listed}, clear {n_false}')
        print(f'threshold poses {n}: blocked {n_true}, movers-only {n_listed}, clear {n_false}')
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
