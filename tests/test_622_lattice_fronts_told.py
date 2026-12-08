#!/usr/bin/env python3
"""The lattice ends tell the bus's own solve what stands in front of each end (awx/lattice_ends.py: told_front,
Fronts.span; awx/lattice_group.py's plan: `end_layers`, `front`).

  python3 tests/test_622_lattice_fronts_told.py

The standard group model hands each bus's solve two things with its ends: for an end whose layer the solve chooses (a
via end), the layers its exit's front is clear on (`end_layers`: every other layer is banned there), and for a single
lane's surface end with a blocked front, where the via before the block stands and how far the copper reaches (`front`:
the solve's LAYER cut). The lattice reads the same fronts for its own prices and told the solve neither: ends were
taken onto layers with a capacitor's pads in front of them, and lanes planned across the pads of the parts round an
array on their teeth's layer -- findings of every round of the loop.

told_front(FR, R, skip, net, via, single, L, p, layers) -> (the layers the end may leave on or None, the span or None):

1. no reading of the fronts: nothing told;
2. an end with a via: the layers whose front reads clear, in the routing layers' order;
3. ...none clear: no reading (the end's laid layer is its own), not an empty list -- that would ban every layer;
4. ...and no span, whatever its own layer's front;
5. a single lane's end with no via, its front blocked with room for a via: the span, as numbers;
6. ...blocked with no room for a via, or clear: nothing;
7. ...a front a via cannot answer (no span read): nothing;
8. a pair's leg with no via: nothing (a pair's fronts are its menu's, both legs');
9. each reading asked for this end's own net, array, point and skip;
10. the plan is written with it for both ends of every lane.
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
    """a reading of the fronts: a level a layer, one span, and every question asked of it"""

    def __init__(self, levels, span=(0.3, 0.6, 0.9, 1.4)):
        self.levels, self.sp, self.asked = levels, span, []

    def level(self, R, skip, net, L, p):
        self.asked.append(('level', R, skip, net, L, p))
        return self.levels.get(L, 0)

    def span(self, R, skip, net, L, p):
        self.asked.append(('span', R, skip, net, L, p))
        return self.sp


told = lambda fr, via, single, L='F.Cu': FL.told_front(fr, 'ARR', 'SKIP', 7, via, single, L, (3, 0), LAYERS)  # noqa: E731

check('1. no reading: nothing told', told(None, True, True) == (None, None) and told(None, False, True) == (None, None))

fr = Reads({'F.Cu': 1, 'In1.Cu': 2})
check('2. a via end: the layers whose front is clear, in the routing layers\' order',
      told(fr, True, True) == (['B.Cu', 'In2.Cu'], None), told(fr, True, True))
check('2. ...a pair\'s leg with a via the same', told(fr, True, False) == (['B.Cu', 'In2.Cu'], None))
check('3. none clear: no reading, not an empty list',
      told(Reads({l_: 1 for l_ in LAYERS}), True, True) == (None, None))
check('4. a via end has no span, whatever its own layer\'s front', told(Reads({'F.Cu': 1}), True, True)[1] is None)

got = told(Reads({'F.Cu': 1}), False, True)
check('5. a single\'s surface end, blocked with room for a via: its span', got == (None, [0.3, 0.6, 0.9, 1.4]), got)
check('5. ...as plain numbers', all(type(v_) is float for v_ in got[1]))
check('6. blocked with no room for a via: nothing', told(Reads({'F.Cu': 2}), False, True) == (None, None))
check('6. clear: nothing', told(Reads({}), False, True) == (None, None))
check('7. a front no via answers: nothing', told(Reads({'F.Cu': 1}, span=None), False, True) == (None, None))
fr = Reads({'F.Cu': 1})
check('8. a pair\'s leg with no via: nothing, and nothing asked', told(fr, False, False) == (None, None) and not fr.asked,
      fr.asked)

fr = Reads({'B.Cu': 1})
FL.told_front(fr, 'ARR', 'SKIP', 7, False, True, 'B.Cu', (3, 0), LAYERS)
check('9. a surface end: its own layer\'s front read, then its span, for its net at its point',
      fr.asked == [('level', 'ARR', 'SKIP', 7, 'B.Cu', (3, 0)), ('span', 'ARR', 'SKIP', 7, 'B.Cu', (3, 0))], fr.asked)
fr = Reads({})
FL.told_front(fr, 'ARR', 'SKIP', 7, True, True, 'B.Cu', (3, 0), LAYERS)
check('9. a via end: every routing layer\'s front read at its point',
      fr.asked == [('level', 'ARR', 'SKIP', 7, l_, (3, 0)) for l_ in LAYERS], fr.asked)

GRP = open(os.path.join(ROOT, 'awx', 'lattice_group.py')).read()
i = GRP.index('FL.told_front(')
blk = GRP[i - 700:i + 500]
check('10. the plan asks it for both ends of a lane', 'for e_ in (0, 1):' in blk and "plan['end_layers'][nm][e_], sp_ = FL.told_front(" in blk)
check('10. ...with whether the end has a via and whether the lane is a single', "r_['via'] is not None, (bus, nm) not in mate" in blk)
check('10. ...and writes a span into the plan\'s fronts', "plan['front'].setdefault(nm, {})[str(e_)] = sp_" in blk)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
