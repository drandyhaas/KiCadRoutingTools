#!/usr/bin/env python3
"""Via must have room: a short lane on two layers needs a place for its change (awx/lattice_ends.py run_takes;
awx/lattice_group.py change_place, read by the array's worth as what must not be).

  python3 tests/test_622_lattice_via_room.py

A lane too short for a change of layer between its two parts (FL.short_len) and with its ends on two layers changes
layer at the via of one of its ends: the lanes' route moves that end's run past its via onto the other end's layer.
Two lanes out of one exit site of an array on two layers, one of them headed for the other's layer at a row part's
stub, had that run lying over the other lane: no place for the change, and the lanes' route found no plan for the bus.
The lattice priced the lane as one change asked; it is now what must not be. Anywhere a place stands, the price stays.

On arrays of a few lattice points (an array's routes and its layers' occupancy, as lattice_ends keeps them):
1. run_takes: a lane with a via, its run past it on one layer, can take another layer where no other lane holds that
   layer along the run; not where one does at any point of it -- where a lane on the layer is free to leave it (not
   holding it), it does not block; not with no via; always on its own exit layer; its own points never block it;
2. change_place: the lane stacked over a lane holding the layer it must take, its other end a row part's stub -- no
   place; over a lane whose two ends stand on that layer -- none; over one that arrives on another -- a place; the
   same lane with the other lane a point beside its run -- a place; its other end taken with a via of its
   own -- a place; its other end another array's route that can take this end's layer -- a place, and none where that
   run too lies over a lane; an end not laid, or no layer asked -- read as a place;
3. a lane whose two ends stand on one layer asks nothing: its run takes its own layer.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

import lattice_ends as FL  # noqa: E402
import lattice_group as LG  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


TOP, MID, LOW = 'top', 'mid', 'low'        # (the pads' layer, an inner one, the far one)


def array(routes):
    """an array of `routes` {leg: (exit layer, [points on it past the via], via or None)}, each laid as lattice_ends
    lays a route: its ball on the pads' layer, its via, its run on the exit layer -- and the layers' occupancy so"""
    R = types.SimpleNamespace(routes={}, occ={TOP: {}, MID: {}, LOW: {}})
    for leg, (L, run, via) in routes.items():
        ball = (run[0][0], run[0][1] + 1)
        pts = [(TOP, ball)] + ([(TOP, via), (L, via)] if via is not None else []) + [(L, p) for p in run]
        R.routes[leg] = {'pts': pts, 'via': via, 'exit': (L, run[-1])}
        for L_, p in pts[1:]:
            R.occ[L_][p] = leg
    return R


COL = [(0, 3), (0, 2), (0, 1), (0, 0)]      # (a run up one column to the edge, the exit its last point)
BESIDE = [(1, 3), (1, 2), (1, 1), (1, 0)]   # (the next column)


def main():
    if not hasattr(FL, 'run_takes') or not hasattr(LG, 'change_place'):
        check('the rule is there (lattice_ends.run_takes, lattice_group.change_place)', False, 'no such rule')
        return 1
    # 1. run_takes
    stacked = array({'a': (MID, COL, (0, 4)), 'b': (LOW, COL, (0, 5))})
    check('1. a run lying over a lane holding the layer it would take: no room for the change',
          FL.run_takes(stacked, 'a', LOW) is False)
    one_pt = array({'a': (MID, COL, (0, 4)), 'b': (LOW, [(2, 2), (1, 2), (1, 1)], (2, 3))})
    one_pt.occ[LOW][(0, 2)] = 'b'
    check('1. ...held at one point of it alone: no room', FL.run_takes(one_pt, 'a', LOW) is False)
    beside = array({'a': (MID, COL, (0, 4)), 'b': (LOW, BESIDE, (1, 5))})
    check('1. the other lane a column beside it: room', FL.run_takes(beside, 'a', LOW) is True)
    novia = array({'a': (TOP, COL, None)})
    check('1. no via of its own: no change there', FL.run_takes(novia, 'a', LOW) is False)
    check('1. its own exit layer: always', FL.run_takes(stacked, 'a', MID) is True)
    own = array({'a': (MID, COL, (0, 4))})
    own.occ[LOW][(0, 2)] = 'a'
    check('1. its own points never block it', FL.run_takes(own, 'a', LOW) is True)
    check('1. a lane with no route: no change there', FL.run_takes(stacked, 'z', LOW) is False)
    check('1. a lane on the layer that does not HOLD it there (it may leave it): room',
          FL.run_takes(stacked, 'a', LOW, holds=lambda o, L: False) is True)
    check('1. ...one that holds it: no room', FL.run_takes(stacked, 'a', LOW, holds=lambda o, L: o == 'b') is False)

    # 2. change_place
    check('2. stacked over the lane holding its layer, its other end a row part\'s stub: NO PLACE',
          LG.change_place(stacked, 'a', LOW, None, False) is False)
    check('2. the same lane, the other lane a column beside its run: a place (left to its price)',
          LG.change_place(beside, 'a', LOW, None, False) is True)
    check('2. stacked, its other end taken with a via of its own: a place',
          LG.change_place(stacked, 'a', LOW, None, True) is True)
    far_ok = array({'a': (LOW, BESIDE, (1, 5))})
    check('2. stacked, its other end another array\'s route that can take this end\'s layer: a place',
          LG.change_place(stacked, 'a', LOW, far_ok, None) is True)
    far_no = array({'a': (LOW, COL, (0, 4)), 'c': (MID, COL, (0, 5))})
    check('2. ...and none where that run too lies over a lane holding the layer it must take',
          LG.change_place(stacked, 'a', LOW, far_no, None) is False)
    # (a lane holds a layer at an end where its two ends both stand on it: the other lane's far end on LOW, or on MID)
    far_end = {'b': LOW}
    holds = lambda R_, o, L: R_.routes.get(o, {}).get('exit', (None,))[0] == L and far_end.get(o) == L   # noqa: E731
    check('2. stacked over a lane whose two ends stand on the layer it must take: NO PLACE',
          LG.change_place(stacked, 'a', LOW, None, False, holds) is False)
    far_end['b'] = MID
    check('2. ...over one that leaves on it and arrives on another, free to leave it: a place (left to its price)',
          LG.change_place(stacked, 'a', LOW, None, False, holds) is True)
    check('2. its other end not laid yet: read as a place', LG.change_place(stacked, 'a', LOW, None, None) is True)
    check('2. its other array not holding it yet: read as a place',
          LG.change_place(stacked, 'a', LOW, array({}), None) is True)
    check('2. no layer asked of it: read as a place', LG.change_place(stacked, 'a', None, None, False) is True)
    check('2. an end of no route here: read as a place', LG.change_place(stacked, 'z', LOW, None, False) is True)

    # 3. a lane on one layer asks nothing
    check('3. its two ends on one layer: its run takes its own layer, stacked or not',
          LG.change_place(stacked, 'b', LOW, None, False) is True and LG.change_place(stacked, 'a', MID, None, False))
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
