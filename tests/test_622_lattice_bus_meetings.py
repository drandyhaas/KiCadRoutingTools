#!/usr/bin/env python3
"""The lattice ends count the MEETINGS of two buses' lanes round the array they share, as the group's own model does
(awx/lattice_group.py sweep, meets, near; awx/lattice_ends.py MEET -- the rule of awx/group_ends.py between_rows).

  python3 tests/test_622_lattice_bus_meetings.py

Several buses leave one array, each toward its own part. A lane that leaves away from where it is headed runs round
the array to get there -- by the side of its bus's cut on the far face that it leaves on -- and meets a lane of
another bus where the two stretches overlap, whatever layers the two leave on: each bus's lanes' route chooses its
own lanes' layers, so every meeting is one more place for the solve between the buses to bring onto two layers. Two
that meet on one layer with their exits near each other meet before any via fits; where neither has a via, on the
one layer neither can leave.

1. sweep: a lane runs from its exit to where it is headed the way that does not pass its bus's cut -- the nearer way
   with the cut behind it, the longer where the cut stands in the nearer;
2. the cases of the group's model's far_tooth (tests/test_622_short_lane_join.py), read as meetings: a lane out by the
   face turned from its part meets every lane of the other buses headed out on the side it goes round -- that side
   of the far face with them -- and none on the other side; one out by a side face meets those between it and its
   part's face alone; one out toward its part meets none;
3. the stretches' overlap, as between_rows reads it: a lane past another's way out beside it; two that ride one
   stretch of the edge; two that cross; not two lanes apart, not two out of one place (a stack), not two into one
   heading; and across the place the edge is counted from as anywhere else;
4. the count is the same read from either lane, and a whole row against a whole row at once is each two alone;
5. near: two exits within the reach round the array, either way, the short way round the corner counted;
6. the prices: a meeting costs what the group's model charges one clear of any via (whole_ends.X_TRUNK), the exits
   are near within that model's own reach (group_ends.NEAR_EXITS), a meeting on one layer there costs a change with
   no room more, and one where neither lane has a via is dearer than any count of the others an array holds.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

import numpy as np  # noqa: E402

import group_ends as ge  # noqa: E402
import lattice_ends as FL  # noqa: E402
import lattice_group as LG  # noqa: E402
import whole_ends as we  # noqa: E402
import whole_frame as wf  # noqa: E402

BAD, NCHK = [], [0]
TIE = wf.TIE_MM
# (a square array's edge, 12 mm a face, 48 mm round: the north face 0..12, the east 12..24, the south 24..36, the
# west 36..48)
P = 48.0
MID = {'N': 6.0, 'E': 18.0, 'S': 30.0, 'W': 42.0}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def heads(face, n, spread=4.0):
    """n lanes headed out by a face, spread evenly about its middle"""
    return [MID[face] + spread * ((i + 0.5) / n - 0.5) for i in range(n)]


def met(s, t, c, others):
    """the lanes of `others` [(exit, heading, cut)] a lane out at s, headed t, its bus's cut c, meets"""
    so = np.array([o[0] for o in others])
    do = np.array([LG.sweep(P, o[0], o[1], o[2]) for o in others])
    return LG.meets(P, np.array([s]), np.array([LG.sweep(P, s, t, c)]), so, do, TIE)[0]


def one(sa, da, sb, db):
    return bool(LG.meets(P, np.array([sa]), np.array([da]), np.array([sb]), np.array([db]), TIE)[0, 0])


def main():
    # 1. the way round, by the cut
    check('1. the cut behind it: the nearer way round (east face to the west, by the north)',
          abs(LG.sweep(P, 14.0, 42.0, 30.0) - (-20.0)) < 1e-9, LG.sweep(P, 14.0, 42.0, 30.0))
    check('1. the cut in the nearer way: the longer way round (the same lane, by the south)',
          abs(LG.sweep(P, 14.0, 42.0, 12.0) - 28.0) < 1e-9, LG.sweep(P, 14.0, 42.0, 12.0))
    check('1. an array of places at once, as one at a time',
          np.allclose(LG.sweep(P, np.array([14.0, 20.0]), 42.0, 18.0), [LG.sweep(P, 14.0, 42.0, 18.0), LG.sweep(P, 20.0, 42.0, 18.0)]))
    # 2. a bus headed west (its far face the east one, its cut a hair past that face's middle); three other buses
    # headed north (9 lanes), east (4) and south (3), each lane straight out
    oth = [(t, t, (t + P / 2) % P) for f, n in (('N', 9), ('E', 4), ('S', 3)) for t in heads(f, n)]
    nn, ne, ns = slice(0, 9), slice(9, 13), slice(13, 16)
    cut = MID['E'] + 0.001
    m, m2 = met(13.0, MID['W'], cut, oth), met(23.0, MID['W'], cut, oth)
    check('2. out by the far face, north of the cut: every lane headed north, none headed south',
          (int(m[nn].sum()), int(m[ns].sum())) == (9, 0), (int(m[nn].sum()), int(m[ne].sum()), int(m[ns].sum())))
    check('2. out by the far face, south of the cut: every lane headed south, none headed north',
          (int(m2[nn].sum()), int(m2[ns].sum())) == (0, 3), (int(m2[nn].sum()), int(m2[ne].sum()), int(m2[ns].sum())))
    m, m2 = met(cut - 0.01, MID['W'], cut, oth), met(cut + 0.01, MID['W'], cut, oth)
    check('2. ...and either side of the cut itself: the lanes headed out by the far face on that side with them',
          (int(m[nn].sum()), int(m[ne].sum()), int(m[ns].sum()), int(m2[nn].sum()), int(m2[ne].sum()), int(m2[ns].sum())) == (9, 2, 0, 0, 2, 3),
          (int(m[nn].sum()), int(m[ne].sum()), int(m[ns].sum()), int(m2[nn].sum()), int(m2[ne].sum()), int(m2[ns].sum())))
    m = met(9.0, MID['W'], cut, oth)
    west_of = sum(1 for t in heads('N', 9) if t < 9.0 - TIE)
    check('2. out by a side face: the lanes between it and its part\'s face alone',
          (int(m[nn].sum()), int(m[ne].sum()), int(m[ns].sum())) == (west_of, 0, 0), (int(m[nn].sum()), int(m[ne].sum()), int(m[ns].sum())))
    m = met(41.0, MID['W'], cut, oth)
    check('2. out toward its part: no lane met', int(m.sum()) == 0, int(m.sum()))
    # 3. the stretches' overlap
    check('3. a lane past another\'s way out beside it', one(5.0, 4.0, 7.0, 0.0))
    check('3. two that ride one stretch of the edge, side by side', one(5.0, 3.0, 5.4, 3.0))
    check('3. two that cross (out in one order, headed in the other)', one(5.0, 4.0, 7.0, -4.0))
    check('3. two lanes apart: no meeting', not one(5.0, 1.0, 7.0, 1.0))
    check('3. two lanes out of one place: no meeting, wherever each is headed', not one(5.0, 3.0, 5.0, -2.0))
    check('3. two lanes into one heading: no meeting', not one(5.0, 3.0, 9.0, -1.0))
    check('3. a lane round the place the edge is counted from, past a way out beyond it -- read from either',
          one(46.0, 5.0, 2.0, 0.0) and one(2.0, 0.0, 46.0, 5.0))
    # 4. either way, and at once
    sa, da = np.array([13.0, 20.0, 31.0, 40.0]), np.array([-19.0, 22.0, 11.0, 2.0])
    sb, db = np.array([3.0, 7.0, 17.0, 29.0, 44.0]), np.array([0.5, -1.0, 2.0, 0.0, -3.0])
    whole = LG.meets(P, sa, da, sb, db, TIE)
    check('4. the count read from either lane is the same', np.array_equal(whole, LG.meets(P, sb, db, sa, da, TIE).T))
    alone = np.array([[one(sa[i], da[i], sb[j], db[j]) for j in range(len(sb))] for i in range(len(sa))])
    check('4. every lane of a row against every lane of another at once: each two of them alone', np.array_equal(whole, alone), whole.tolist())
    # 5. near
    nr = LG.near(P, np.array([2.0, 2.0, 2.0]), np.array([10.0, 30.0, 44.0]), 8.0)
    check('5. within the reach one way, not at the far side, within it round the corner',
          nr.shape == (3, 3) and nr[0].tolist() == [True, False, True], nr[0].tolist())
    # 6. the prices
    check('6. a meeting: the group\'s model\'s own price of one clear of any via', FL.MEET == we.X_TRUNK, (FL.MEET, we.X_TRUNK))
    check('6. ...under a via\'s', 0 < FL.MEET < FL.VIA, FL.MEET)
    check('6. near: within the group\'s model\'s own reach, a length', ge.NEAR_EXITS > 0, ge.NEAR_EXITS)
    check('6. on one layer with the exits near: a change with no room for it more', FL.TIGHT > FL.MEET, (FL.TIGHT, FL.MEET))
    check('6. neither with a via: dearer than a hundred meetings and ten changes with no room',
          FL.FRONT2 > 100 * FL.MEET + 10 * FL.TIGHT, (FL.FRONT2, FL.MEET, FL.TIGHT))
    print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks pass')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
