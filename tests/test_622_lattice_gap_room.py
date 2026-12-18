#!/usr/bin/env python3
"""The crossings a bus's lanes must make in the gap between its two arrays are counted against the gap's room,
whatever the layers (awx/lattice_ends.py: gap_sizes, Gap, gap_over, gap_one).

  python3 tests/test_622_lattice_gap_room.py

Two lanes that leave one array in one order and arrive round the other in the other cross on the way. The lattice
counted such a crossing only where the two lanes share a layer, so on four layers it spread a bus over them until
no two lanes of a layer were out of order and called that no crossing -- a bus between two arrays three millimetres
apart was handed ends with 287 crossings on two layers, 200 of them in a gap that holds one or two a lane, and the
lanes' route had no plan for it. Every crossing in the gap is counted against the room the route gives it there
(whole_solve): inside the stretch the two lanes share; a lane's crossers on one side of it met in turn, the nearer
first, each a step after the one before; its crossers of one layer a slot apart; two lanes on one layer with no
room for a change of layer, no place at all. Two lanes that arrive on one side ring of the destination cross there.

1. the sizes are the route's own, off the run's rules;
2. six lanes of one layer bound for a ring, each out of order with a near-face lane of another layer whose stretch of
   the gap is two steps long: the gap holds one of the six -- five are what must not be;
3. the same lanes with a long gap between the arrays: every crossing held;
4. two lanes of one ring out of order: they cross on the ring, not in the gap;
5. one lane across ten of another layer, a millimetre and a half of gap: held -- it runs across them a sweep's step
   apart, and each of them holds one crossing;
6. two lanes on ONE layer out of order in the gap, neither with room for a change of layer: no place for it, on
   either; with room for a change, a crossing as any other;
7. a lane's crossers on one side of it are met the nearer first, each a step after the one before, whatever their
   layers: three lanes on three layers in a window of two steps -- one has no place;
8. the count for one lane against the others as they stand is the whole bus's count for it (random buses);
9. the gap as the route's frame reads it: the face turned to the source, the rings, the far face by its cut;
10. a gap with room for every two of its bus's lanes to cross a lane pitch apart is not counted, and the count of
    such a bus is nothing (random buses) -- none where a lane is held to its layer.
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import numpy as np  # noqa: E402
import lattice_ends as FL  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


if not all(hasattr(FL, n_) for n_ in ('gap_sizes', 'Gap', 'gap_over', 'gap_others', 'gap_one', 'gap_roomy')):
    check('the lattice counts the crossings in the gap against its room (lattice_ends.gap_over)', False,
          'no such count: a crossing is counted only where the two lanes share a layer')
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    sys.exit(1)

RULES = dict(clearance=0.1, track=0.1)
SZ = FL.gap_sizes(RULES)


def over(rows, sizes=SZ, only=None):
    """gap_over of `rows` [(place at the source, at the destination, side, entry, end, layer, fixed)]"""
    a = [np.array([r_[i_] for r_ in rows], dtype=t_) for i_, t_ in enumerate((float, float, int, float, float, int, bool))]
    return FL.gap_over(*a, sizes, only=only)


# 1. the sizes
check('1. the lane pitch is the route\'s: the track, the clearance it hugs at and its margin', abs(SZ[0] - 0.225) < 1e-9, SZ)
check('1. ...a sweep\'s step the pitch of a lane that runs across at the steepest the route lays', abs(SZ[1] - 0.225 / 17 ** 0.5) < 1e-9, SZ)
check('1. ...a crossing a clearance from both lanes\' ends, the solve\'s step a fifth of the pitch',
      abs(SZ[2] - 0.105) < 1e-9 and abs(SZ[3] - 0.045) < 1e-9, SZ)

# 2. in order on each layer, out of order across them, a short gap
short = [(0, 10, 0, 0.0, 0.26, 1, True)] + [(i_, i_, 1, 0.0, 0.26, 0, True) for i_ in range(1, 7)]
got = over(short)
check('2. six lanes of one layer across a near-face lane of another, its stretch two steps: one held, five not',
      got.tolist() == [5, 0, 0, 0, 0, 0, 0], got.tolist())

# 3. the same, a long gap
long_ = [(0, 10, 0, 0.0, 3.0, 1, True)] + [(i_, i_, 1, 0.0, 3.0, 0, True) for i_ in range(1, 7)]
got = over(long_)
check('3. ...the same lanes with three millimetres of gap: every crossing held', int(got.sum()) == 0, got.tolist())

# 4. one ring's lanes cross on the ring
ring = [(0, 5, 1, 0.0, 0.26, 0, True), (1, 4, 1, 0.0, 0.26, 1, True), (2, 3, 1, 0.0, 0.26, 2, True)]
got = over(ring)
check('4. three lanes of one ring, every two out of order: none in the gap', int(got.sum()) == 0, got.tolist())
two = [(0, 5, 1, 0.0, 0.26, 0, True), (1, 4, 2, 0.0, 0.26, 0, True)]
got = over(two)
check('4. ...two lanes of TWO rings out of order on one layer: in the gap, and no place there', got.tolist() == [1, 1], got.tolist())

# 5. a lane across a river
river = [(0, 100, 0, 0.0, 1.5, 1, True)] + [(i_, i_, 0, 0.0, 1.5, 0, True) for i_ in range(1, 11)]
got = over(river)
check('5. one lane across ten of another layer, 1.5 mm of gap: held', int(got.sum()) == 0, got.tolist())
tight = [(0, 100, 0, 0.0, 0.6, 1, True)] + [(i_, i_, 0, 0.0, 0.6, 0, True) for i_ in range(1, 11)]
got = over(tight)
check('5. ...the same in 0.6 mm: the lane that runs across them has places for five', got.tolist() == [5] + [0] * 10, got.tolist())

# 6. one layer
same = [(0, 1, 0, 0.0, 1.0, 0, True), (1, 0, 0, 0.0, 1.0, 0, True)]
check('6. two lanes on one layer, neither with room for a change: no place to cross', over(same).tolist() == [1, 1], over(same).tolist())
free = [(0, 1, 0, 0.0, 1.0, 0, True), (1, 0, 0, 0.0, 1.0, 0, False)]
check('6. ...one of them with room for a change: a crossing as any other, held', int(over(free).sum()) == 0, over(free).tolist())

# 7. the nearer first, a step apart, whatever the layers
three = [(0, 10, 0, 0.0, 0.26, 3, True)] + [(i_, i_, 1, 0.0, 0.26, i_ - 1, True) for i_ in range(1, 4)]
got = over(three)
check('7. three lanes on three layers past a lane with two steps of gap: the third has no place', got.tolist() == [1, 0, 0, 0], got.tolist())
both = [(5, 10, 0, 0.0, 0.26, 4, True), (4, 20, 0, 0.0, 0.26, 0, True), (3, 30, 0, 0.0, 0.26, 1, True),
        (6, 1, 1, 0.0, 0.26, 2, True), (7, 2, 1, 0.0, 0.26, 3, True)]
got = over(both, only=0)
check('7. ...two before it and two after, on four layers, two steps: each side met in its own turn, all four held', got == 0, got)
both[3] = (6, 1, 1, 0.0, 0.26, 0, True)
got = over(both, only=0)
check('7. ...one of each side on one layer: that layer\'s second has no place, a slot after the first', got == 1, got)

# 8. one lane against the others
rng, bad = random.Random(7), 0
for _t in range(200):
    n = rng.randint(2, 14)
    rows = []
    src, dst = rng.sample(range(100), n), rng.sample(range(100), n)
    for i_ in range(n):
        sd = rng.choice([0, 0, 1, 2])
        en = rng.uniform(0.0, 1.0)
        rows.append((src[i_], dst[i_], sd, en, en + rng.uniform(0.1, 1.2) if sd == 0 else None, rng.randint(0, 3), rng.random() < 0.7))
    h = min((r_[4] for r_ in rows if r_[4] is not None), default=1.5)
    full = over([r_[:4] + (h if r_[4] is None else r_[4],) + r_[5:] for r_ in rows])
    for i_ in range(n):
        ot = [r_ for j_, r_ in enumerate(rows) if j_ != i_]
        o = FL.gap_others(np.array([r_[0] for r_ in ot], float), np.array([r_[1] for r_ in ot], float), np.array([r_[2] for r_ in ot]),
                          np.array([r_[3] for r_ in ot], float), np.array([np.nan if r_[4] is None else r_[4] for r_ in ot], float),
                          np.array([r_[5] for r_ in ot]), 4, np.array([r_[6] for r_ in ot], bool),
                          np.array([i_ > j_ for j_ in range(n) if j_ != i_], bool))
        r = rows[i_]
        bad += FL.gap_one(o, float(r[0]), float(r[1]), r[2], r[3], h if r[4] is None else r[4], r[5], r[6], h, SZ) != full[i_]
check('8. the count for one lane against the others is the whole bus\'s count for it, 200 random buses', bad == 0, bad)

# 9. the gap
g = FL.Gap((0.0, 0.0, 10.0, 10.0), (14.0, 2.0, 24.0, 8.0))          # (the destination east of the source)
check('9. the near face is the one turned to the source', g.near == 'W' and g.far == 'E', (g.near, g.far))
check('9. ...a lane there ends in the gap; one on a side face rides that side\'s ring',
      g.side('W', False) == 0 and {g.side('N', False), g.side('S', False)} == {1, 2})
check('9. ...on the far face, the ring of its side of the cut: before it the ring passed before the far face',
      g.side('E', True) == g.side(g.pre, False) and g.side('E', False) != g.side('E', True))
check('9. ...and the gap\'s line runs from the source\'s middle to the destination\'s', abs(g.u((19.0, 5.0)) - g.u((5.0, 5.0)) - 14.0) < 1e-9)

# 10. a gap with room for whatever its lanes ask is not counted
roomy = counted = wrong = 0
for _ in range(1500):
    n = rng.randint(2, 30)
    sbox = (0.0, 0.0, 8.0, 8.0)
    dbox = (8.0 + rng.uniform(0.5, 12.0), 0.0, 28.0, 8.0)
    g = FL.Gap(sbox, dbox)
    side = np.array([rng.choice([0, 0, 1, 2]) for _i in range(n)])
    # (each lane leaves anywhere on the source's ring and arrives anywhere on the destination's; a ring's lane leaves
    # the gap at the arrival line)
    entry = np.array([g.u((rng.choice([0.0, 8.0, rng.uniform(0.0, 8.0)]), rng.uniform(0.0, 8.0))) for _i in range(n)])
    ends = np.array([g.u((rng.choice([dbox[0], dbox[2], rng.uniform(dbox[0], dbox[2])]), rng.uniform(0.0, 8.0))) for _i in range(n)])
    h = float(ends[side == 0].min()) if (side == 0).any() else g.hbox
    got = FL.gap_over(np.array(rng.sample(range(100), n), float), np.array(rng.sample(range(100), n), float), side, entry,
                      np.where(side == 0, ends, h), np.array([rng.randrange(4) for _i in range(n)]), np.zeros(n, bool), SZ)
    counted += bool(got.sum())
    if FL.gap_roomy(g, sbox, dbox, n, False, SZ):
        roomy += 1
        wrong += bool(got.sum())
check('10. a gap with room for every two of its lanes a lane pitch apart is not counted, and the count of such a bus '
      'is nothing: 1500 random buses', wrong == 0 and roomy > 100 and counted > 20, (roomy, counted, wrong))
check('10. ...none where a lane is held to its layer', not FL.gap_roomy(FL.Gap((0.0, 0.0, 8.0, 8.0), (60.0, 0.0, 68.0, 8.0)),
                                                                     (0.0, 0.0, 8.0, 8.0), (60.0, 0.0, 68.0, 8.0), 4, True, SZ))

print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
sys.exit(1 if BAD else 0)
