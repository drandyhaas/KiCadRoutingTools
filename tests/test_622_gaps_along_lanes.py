#!/usr/bin/env python3
"""The geometry's static sides hold the lanes crossing a ROW of islands -- islands one after the other along the
lanes -- to the room each gap of the row has (awx/corridor.py: push_along, crossing_in_order; awx/whole_geo.py's
static sides).

  python3 tests/test_622_gaps_along_lanes.py

Measured only ACROSS the lanes (two islands one above the other), a row of another bus's vias along the lanes, two
gaps of one lane's room each, took two lanes crossing in each: the audit found both short of a via every round and the
lane the snap could not lay shipped open.

1. crossing_in_order: lanes crossing a gap stand next to its islands on their side -- in order; a crossing lane
   behind one that passes both on its side -- not;
2. push_along on a row of four islands, the last two gaps one lane's room each: the cheapest lane next to an island
   is moved to cross elsewhere, and the one after it in turn;
3. ...a lane NOT next to its island is never moved (moved over, it would cross the lane between);
4. ...a move that puts a gap whose crossings were in order out of order is not taken;
5. ...the last gap holds its crossing lanes after the moves;
6. a gap that holds its crossing lanes moves nothing; a barred move (the lane's own fixed end) is not taken, nor one
   moved before (`pushed`);
7. the geometry asks push_along;
8. rows_met: islands nearer each other than a lane's room are one ROW to a lane, held to one side of it, joined through those the lane meets on a layer of its
   own: two rows it runs between are not one because they are joined round its end, or on a layer it is not on.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import corridor  # noqa: E402

BAD = []
N = [0]


def check(what, got, want=True):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


# 1. lanes in the order at the islands, lowest offset first; -1 below the island, +1 above
check('1. two lanes crossing up, next to the islands: in order',
      corridor.crossing_in_order(['p', 'q', 'r'], ['p', 'q', 'r'], {'p': -1, 'q': -1, 'r': -1},
                                 {'p': -1, 'q': 1, 'r': 1}), True)
check('1. ...one crossing up behind one that stays below: not',
      corridor.crossing_in_order(['p', 'q', 'r'], ['p', 'q', 'r'], {'p': -1, 'q': -1, 'r': -1},
                                 {'p': 1, 'q': -1, 'r': -1}), False)
check('1. ...one coming up beside the island, one already above nearer it: not',
      corridor.crossing_in_order(['p', 'q'], ['p', 'q'], {'p': 1, 'q': -1}, {'p': 1, 'q': 1}), False)

# 2-5. a row of four islands 0..3 along the lanes; gaps (0, 1) wide, (1, 2) and (2, 3) one lane's room each.
# Lane w meets 1..3, x, y, z all four; above island 3 is the only side with room (its other side a box)
LMIN, BAR = 0.186, 0.128
holds = lambda ls: (2 * BAR + LMIN * (len(ls) - 1)) if ls else 0.0   # noqa: E731
ALONG = [(2, 3, 0.375), (1, 2, 0.401), (0, 1, 1.27)]
SIDES = {'w': {1: -1, 2: -1, 3: 1}, 'x': {0: -1, 1: -1, 2: -1, 3: 1}, 'y': {0: 1, 1: -1, 2: 1, 3: 1},
         'z': {0: -1, 1: -1, 2: 1, 3: 1}}
ORDER = {0: ['x', 'y', 'z'], 1: ['w', 'x', 'y', 'z'], 2: ['w', 'x', 'y', 'z'], 3: ['w', 'x', 'y', 'z']}
COST = {('x', 2, 1): 0.82, ('z', 1, 1): 1.28, ('y', 1, 1): 1.50}


def run(sides, barred=lambda n, ii, sd: ii == 3 and sd < 0, pushed=None, along=ALONG):
    return corridor.push_along(along, sorted(sides), lambda n, ii: sides[n].get(ii), lambda ii: ORDER[ii],
                               lambda n, ii, sd: COST.get((n, ii, sd), 5.0), barred, holds,
                               set() if pushed is None else pushed)


got = run(SIDES)
check('2. the cheapest lane next to its island moved, then the next: x above 2, z above 1',
      [(n, ii, sd) for n, ii, sd, _c, _g in got], [('x', 2, 1), ('z', 1, 1)])
check('3. ...w, behind x below 2, never moved there', any(n == 'w' and ii == 2 for n, ii, _s, _c, _g in got), False)
check('4. ...y above 1 not taken: z crosses up before 1 and would come up behind y',
      any(n == 'y' for n, _i, _s, _c, _g in got), False)
after = {n: dict(s) for n, s in SIDES.items()}
for n, ii, sd, _c, _g in got:
    after[n][ii] = sd
cross23 = [n for n in sorted(after) if 2 in after[n] and 3 in after[n] and after[n][2] != after[n][3]]
check('5. ...the last gap holds its crossing lanes after the moves', holds(cross23) <= 0.375, True)

check('6. a gap that holds its lanes: nothing moved', run(SIDES, along=[(0, 1, 1.27)]), [])
check('6. ...the cheapest lane barred (its own end at the island): not moved there',
      any(n == 'x' and ii == 2 for n, ii, _s, _c, _g in run(SIDES, barred=lambda n, ii, sd: (ii == 3 and sd < 0)
                                                            or (n, ii) == ('x', 2))), False)
check('6. ...nor one moved there before', any(n == 'x' and ii == 2 for n, ii, _s, _c, _g in
                                               run(SIDES, pushed={('x', 2)})), False)

GEO = open(os.path.join(ROOT, 'awx', 'whole_geo.py')).read()
check("7. the geometry's static sides ask push_along", '_cor.push_along(' in GEO)

# (islands 0..2 above a lane on F, 3..5 below it, each three a row; 6 joins the two behind the lane's end, 7 on B alone)
F_, B_, every = frozenset('F'), frozenset('B'), frozenset('FB')
ON = {**dict.fromkeys(range(7), every), 7: B_}
near = {i: [] for i in ON}
for a, b in ((0, 1), (1, 2), (3, 4), (4, 5), (0, 6), (6, 3), (2, 7), (7, 5)):
    near[a].append((b, ON[a] & ON[b]))
    near[b].append((a, ON[a] & ON[b]))
meets = dict.fromkeys((0, 1, 2, 3, 4, 5), {'F'})
check('8. two rows a lane runs between, joined behind its end and on another layer: two rows', corridor.rows_met(meets, near), [[0, 1, 2], [3, 4, 5]])
check('8. ...one row to a lane that meets what joins them', corridor.rows_met({**meets, 6: {'F'}}, near), [[0, 1, 2, 3, 4, 5, 6]])
check('8. ...on the layer of what joins them: one', corridor.rows_met({**dict.fromkeys(range(6), {'B'}), 7: {'B'}}, near), [[0, 1, 2, 3, 4, 5, 7]])
check('8. ...an island by itself is no row', corridor.rows_met({0: {'F'}, 4: {'F'}}, near), [])
check('8. the geometry holds a lane to one side of the rows it meets', '_cor.rows_met(' in GEO)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
