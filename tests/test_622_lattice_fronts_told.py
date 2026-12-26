#!/usr/bin/env python3
"""The lattice ends tell the bus's own solve which layers an end may leave on (awx/lattice_ends.py: told_front; awx/lattice_group.py's plan: `end_layers`).

  python3 tests/test_622_lattice_fronts_told.py

told_front(FR, R, skip, net, via, L, p, layers) -> the layers the end may leave on, or None:

1. no reading of the fronts: nothing told;
2. an end with a via: the layers on which no part stands so near before the exit that no via fits between, in the routing layers' order -- what stands farther ahead is
   none of its business: the search measured the way past it;
3. ...none open: no reading (the end's laid layer is its own), not an empty list -- that would ban every layer;
4. an end with no via: nothing, and nothing asked: its layer is its pad's;
5. each reading asked for this end's own net, array, point and skip;
6. the plan is written with it for both ends of every lane, and nothing is told of a change of layer before what stands ahead.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import lattice_ends as FL  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


LAYERS = ['F.Cu', 'B.Cu', 'In1.Cu', 'In2.Cu']


class Reads:
    """a reading of the fronts: a level a layer, and every question asked of it"""

    def __init__(self, levels):
        self.levels, self.asked = levels, []

    def level(self, R, skip, net, L, p):
        self.asked.append((R, skip, net, L, p))
        return self.levels.get(L, 0)


told = lambda fr, via: FL.told_front(fr, 'ARR', 'SKIP', 7, via, (3, 0), LAYERS)  # noqa: E731

check('1. no reading: nothing told', told(None, True) is None and told(None, False) is None)
got = told(Reads({'F.Cu': 1, 'In1.Cu': 2}), True)
check('2. a via end: the layers not blocked right before it, in the routing layers\' order', got == ['F.Cu', 'B.Cu', 'In2.Cu'], got)
check('3. none open: no reading, not an empty list', told(Reads({l_: 2 for l_ in LAYERS}), True) is None)
fr = Reads({'F.Cu': 2})
check('4. an end with no via: nothing, and nothing asked', told(fr, False) is None and not fr.asked, fr.asked)
fr = Reads({})
told(fr, True)
check('5. every routing layer\'s front read at its point, for its net', fr.asked == [('ARR', 'SKIP', 7, l_, (3, 0)) for l_ in LAYERS], fr.asked)

GRP = open(os.path.join(ROOT, 'awx', 'lattice_group.py')).read()
i = GRP.index('FL.told_front(')
blk = GRP[i - 700:i + 200]
check('6. the plan asks it for both ends of a lane', 'for e_ in (0, 1):' in blk and "plan['end_layers'][nm][e_] = FL.told_front(" in blk)
check('6. ...with whether the end has a via', "r_['via'] is not None" in blk)
check('6. ...and writes no span', "plan['front']" not in GRP)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
