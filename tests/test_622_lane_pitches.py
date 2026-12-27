#!/usr/bin/env python3
"""The lanes' pitches at a run's or a rung's sizes (awx/rules.py: pitches).

  python3 tests/test_622_lane_pitches.py

The chain's own lane keeps its two pitches to the bit; any other lane's are scaled as its slice (its track, the clearance and the hug), never under it, so a
rung with a narrower track plans its lanes nearer each other.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
import rules as R  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def sizes(track, via, clearance=0.09, drill=0.15):
    return R.Rules.from_router_config(types.SimpleNamespace(clearance=clearance, track_width=track, via_size=via,
                                                            via_drill=drill), fan_track=track)


BELOW = [(0.1254, 0.3), (0.1008, 0.25), (0.0762, 0.25)]

# 4. the pitches
check('the chain\'s own lane: its own two pitches, to the bit',
      R.pitches(R.TRACK, R.SPEC_CLEARANCE) == (R.LANE_PITCH, R.EXIT_PITCH), R.pitches(R.TRACK, R.SPEC_CLEARANCE))
ref_slice = R.Rules().lane_slice
for trk, clr in ((0.0762, 0.09), (0.1, 0.1), (0.15, 0.1), (0.2, 0.15)):
    lp, ep = R.pitches(trk, clr)
    sl = round(trk + clr + R.HUG_OVER, 6)
    check(f'a {trk:g} lane at {clr:g}: the two pitches scaled as its slice, never under it',
          abs(lp - R.LANE_PITCH * sl / ref_slice) < 1e-6 and abs(ep - R.EXIT_PITCH * sl / ref_slice) < 1e-6
          and lp >= sl and ep >= sl, (lp, ep, sl))
check('...finer for a narrower lane, wider for a wider one',
      R.pitches(0.0762, 0.09)[0] < R.LANE_PITCH < R.pitches(0.15, 0.1)[0])
rung = sizes(*BELOW[0])
check('a run\'s rules carry them', (rung.lane_pitch, rung.exit_pitch) == R.pitches(BELOW[0][0], 0.09),
      (rung.lane_pitch, rung.exit_pitch))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
