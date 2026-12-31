#!/usr/bin/env python3
"""The strip between a part's edge and what stands right before it: no more lanes come out there than fit (awx/one_sides.py right_before, Passing.crosses; awx/one_search.py full, relieve).

  python3 tests/test_622_strip_before_part.py

1. right_before: the places in front of a thing, on its layer alone, how many lanes wide the strip is between the two, where it is narrowest; two things, two strips; none before one that leaves
   room for more than a few lanes, nor beside it;
2. a way that comes out in front of the thing stands in its strip, by the side it goes off to, at either end; one that only passes does not;
3. nobody is put off for a strip till the field has settled; then it is a passage like any, those too many are laid again, a pair as wide as it is; where not all find a way so, all is as it
   was; a field with no strip over-full is not touched.
"""
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import lane_ways as LW  # noqa: E402
import one_search as OS  # noqa: E402
import one_sides as SI  # noqa: E402
import round_room  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


LAYERS = ['F.Cu', 'B.Cu']


def board(*bars):
    """`bars` [(x0, x1, y, layer)] of copper 0.2 mm wide"""
    seg = [types.SimpleNamespace(start_x=a, start_y=y, end_x=b, end_y=y, width=0.2, layer=L, net_id=99) for a, b, y, L in bars]
    info = types.SimpleNamespace(board_outline=[(-20, -20), (40, -20), (40, 40), (-20, 40)], board_bounds=(-20, -20, 40, 40), board_cutouts=[])
    pcb = types.SimpleNamespace(footprints={}, vias=[], segments=seg, board_info=info, zones=[], keepouts=[], nets={})
    return round_room.Beside(pcb, LAYERS, 0.1, 0.1, 0.02, 0.23, edge=0.2)


# (the source below, its edge along y = 4; the part above, its lower edge along y = 10, a place every half millimetre)
A, B = (types.SimpleNamespace(ref=r, xy=lambda q, y=y: (0.5 * q, y), face=lambda q, f=f: f) for r, y, f in (('A', 4.0, 'S'), ('B', 10.0, 'N')))
BOX, QS = {'A': (0.0, 0.0, 10.0, 4.0), 'B': (0.0, 10.0, 10.0, 14.0)}, list(range(1, 20))


def read(*bars):
    W = LW.Ways(board(*bars), BOX, BOX, {'A': (), 'B': ()})
    x = types.SimpleNamespace(lane_ways=W, layers=LAYERS)
    w = W.between('A', [A.xy(q) for q in QS], 'B', [B.xy(q) for q in QS])
    return SI.right_before(x, A, QS), SI.right_before(x, B, QS), w


# ---- 1. (0.55 mm from the edge to the bar's middle: 0.45 to its copper, 0.45 - 0.16 = 0.29 for the lanes' middles at 0.23 a lane)
bare, got, _w = read((4.0, 6.0, 9.45, 'F.Cu'), (8.0, 9.0, 9.7, 'F.Cu'), (1.0, 2.0, 7.0, 'F.Cu'))
at = {0.5 * q: v for q, v in zip(QS, got['F.Cu']) if v is not None}
check('1. the places in front of each thing, on its layer alone', sorted(at) == [4.0, 4.5, 5.0, 5.5, 6.0, 8.0, 8.5, 9.0] and got['B.Cu'] == [None] * 19 == bare['F.Cu'], sorted(at))
check('1. two things, two strips', len({v[0] for v in at.values()}) == 2 and at[4.0][0] == at[6.0][0] != at[8.0][0] and at[4.0][0][0] == 'B', {k: v[0] for k, v in at.items()})
bar = board().bar
check('1. as wide as what a lane\'s middle has between the two, and one lane more', all(abs(at[a][1] - ((d - bar) / 0.23 + 1.0)) < 0.02 for a, d in ((5.0, 0.45), (8.5, 0.2))), (at[5.0][1], at[8.5][1], bar))
slant = read((4.0, 4.4, 9.45, 'F.Cu'), (4.5, 6.0, 9.6, 'F.Cu'))[1]['F.Cu']
check('1. ...where it is narrowest', {round(v[1], 6) for v in slant if v is not None} == {round((0.3 - bar) / 0.23 + 1.0, 6)}, [v and v[1] for v in slant])

# ---- 2.
before = read((4.0, 6.0, 9.45, 'F.Cu'), (4.0, 6.0, 4.55, 'B.Cu'))
P = SI.Passing(before[2], [], before=before[:2])
strips = lambda L, p, q: {g[1][0]: g[1][-1] for g in P.crosses(L, QS.index(p), QS.index(q), False) if len(g) > 2}          # noqa: E731
check('2. out before the thing: in its strip, by the side it comes from', (strips('F.Cu', 2, 10), strips('F.Cu', 18, 10)) == ({'B': 1}, {'B': -1}) or (strips('F.Cu', 2, 10), strips('F.Cu', 18, 10)) == ({'B': -1}, {'B': 1}),
      (strips('F.Cu', 2, 10), strips('F.Cu', 18, 10)))
check('2. ...at the source as well', len(strips('B.Cu', 10, 2)) == 1 and 'A' in strips('B.Cu', 10, 2) and strips('B.Cu', 10, 2) != strips('B.Cu', 10, 18), (strips('B.Cu', 10, 2), strips('B.Cu', 10, 18)))
check('2. one that only passes, or comes out beside it, in none', not strips('F.Cu', 2, 14) and not strips('F.Cu', 10, 7) and not strips('B.Cu', 2, 10), (strips('F.Cu', 2, 14), strips('F.Cu', 10, 7)))
check('2. the passages it goes through beside', all(len(g) == 2 or g[2] is True for g in P.crosses('F.Cu', 1, 9, False)))

# ---- 3.
STRIP = ('F', ('B', 'C1', 'N', 7, 1), True)


def settled(room, widths, found=True):
    """a search's half with lanes `widths` {name: width} in one strip with `room`: (whom lane x would put off for it before and after relieve, what was laid again, is it kept)"""
    asked = []
    Q = types.SimpleNamespace(lanes={k: types.SimpleNamespace(width=v) for k, v in {**widths, 'x': 1.0}.items()}, p={k: 1.0 + n for n, k in enumerate(widths)}, _through=None, strips=False,
                              way={**{k: ('F', 0, 0, 0, 0, {'mid': ('F', False, 0.0, (), {STRIP: room, ('F', 1): 9.0})}) for k in widths}, 'x': None}, log=lambda *_a, **_k: None)
    Q.through, Q.lanes_laid = lambda: OS.Search.through(Q), lambda: [(k, w) for k, w in Q.way.items() if w is not None]
    Q.too_many = lambda *its: OS.Search.too_many(Q, *its)
    Q.lay_again = lambda keys: (asked.append((list(keys), Q.strips)), found)[1]
    before = OS.Search.full(Q, {STRIP: room}, 'x')
    OS.Search.relieve(Q)
    return before, OS.Search.full(Q, {STRIP: room}, 'x'), asked, Q.strips


one = {'a': 1.0, 'b': 1.0, 'c': 1.0}
check('3. three lanes with room for two: laid again once the field has settled, and from then on one too many puts off those that cost least', settled(2.0, one) == (set(), {'a', 'b'}, [([], True)], True), settled(2.0, one))
check('3. ...where not all find a way then, as it was', settled(2.0, one, found=False) == (set(), set(), [([], True)], False), settled(2.0, one, found=False))
check('3. with room for all nothing is touched', settled(3.0, one) == (set(), set(), [], False), settled(3.0, one))
check('3. a pair as wide as it is', settled(2.5, {'a': 1.0, 'P': 2.0})[2:] == ([([], True)], True) and settled(3.0, {'a': 1.0, 'P': 2.0})[2:] == ([], False), settled(2.5, {'a': 1.0, 'P': 2.0}))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
