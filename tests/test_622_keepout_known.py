#!/usr/bin/env python3
"""A keep-out area is fixed copper to everything that lays a bus's lanes (awx/whole_passages.py: keepout_pieces).

  python3 tests/test_622_keepout_known.py

A rule area with tracks not allowed, or a logo in the solder mask, carries no copper, but no lane may run on its
layers there and no via may stand in it. The census (the solve's passages, the embedding's fixed copper) and the audit
read such areas; the frame geometry, the solve's passive regions and its places for a change of layer did not. A logo
a millimetre in front of an array's face was open board to those three: lanes were laid up to a millimetre inside it
and changes planned in the strip before it, the embedding read each out to the nearest free place on its own, and two
lanes the plan keeps apart stood across each other on one layer for every round after.

keepout_pieces is the one reading: [(the area's index, the audit's name for it, its routing layers, its boxes)].

1. an area that fills more than half its box is that box, whole, a round one and one with a nick no lane goes into too;
2. an area whose box holds a notch or a hollow several lanes wide is cut into parts that leave it open, each a piece of its own by a label of
   its own, together covering the area: whole, an area along two sides of a pair of arrays covered both of them and all between, and every
   lane the ends had put on its layer was taken off it or sent round the box, across the others;
2b. a part that is sparse all the same is cut into slabs a lane pitch deep;
3. the layers are the area's routing layers, in the routing layers' own order;
4. an area on no routing layer is left out, and the others keep the audit's index for them;
5. the census, the frame geometry, the solve's regions and its via cuts all read keepout_pieces or the audit's areas.
"""
import os
import sys
import types

import numpy as np
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


SQUARE = np.array([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)])
# a ring 4 x 4 round a hollow 3 x 3: 7 of its box's 16 square millimetres
RING, HOLE = np.array([(10.0, 0.0), (14.0, 0.0), (14.0, 4.0), (10.0, 4.0)]), np.array([(10.5, 0.5), (13.5, 0.5), (13.5, 3.5), (10.5, 3.5)])
# an elbow along two sides of a place 26 x 14 (more than half its box), a disc, a square with a nick, a thin wedge
ELBOW = np.array([(100.0, 0.0), (140.0, 0.0), (140.0, 16.0), (114.0, 16.0), (114.0, 30.0), (100.0, 30.0)])
ROUNDED = np.array([(30 + 4 * np.cos(a), 4 * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 48, endpoint=False)])
NICKED = np.array([(40.0, 0.0), (44.0, 0.0), (44.0, 4.0), (42.4, 4.0), (42.4, 3.4), (42.0, 3.4), (42.0, 4.0), (40.0, 4.0)])
WEDGE = np.array([(50.0, 0.0), (51.0, 0.0), (50.0, 1.0)]) @ np.array([[1.0, 0.0], [0.7, 0.4]])
AREAS = [(SQUARE, [], {'F.Cu'}, None),
         (np.array([(20.0, 0.0), (21.0, 0.0), (21.0, 1.0), (20.0, 1.0)]), [], {'User.1'}, None),
         (RING, [HOLE], {'In2.Cu', 'F.Cu', 'B.Cu'}, None),
         (ELBOW, [], {'In2.Cu'}, None),
         (ROUNDED, [], {'F.Cu'}, None),
         (NICKED, [], {'F.Cu'}, None),
         (WEDGE, [], {'B.Cu'}, None)]
stub = types.ModuleType('plan_audit')                 # (the audit's reading of the board's areas, given)
stub.keepout_areas = lambda pcb, layers: AREAS
sys.modules['plan_audit'] = stub
import whole_passages as wp  # noqa: E402

LAYN = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
PMIN = 0.25
got = wp.keepout_pieces(None, LAYN, PMIN)
by = {lab: (i, la, bxs) for i, lab, la, bxs in got}

check('1. a blob is its box, whole', by.get('keepout K0', (None, None, None))[2] == [(0.0, 0.0, 2.0, 2.0)], by.get('keepout K0'))
union = lambda bs: unary_union([box(*b) for b in bs])       # noqa: E731
for i, name, hollow in ((2, 'a ring', (10.5, 0.5, 13.5, 3.5)), (3, 'an elbow', (114.0, 16.0, 140.0, 30.0))):
    its = [(lab, bxs) for i_, lab, _la, bxs in got if i_ == i]
    every = union([b for _l, bxs in its for b in bxs])
    check(f'2. {name} is cut into a few parts, each by a label of its own', 1 < len(its) <= 6 and len({lab for lab, _b in its}) == len(its), its)
    check(f'2. ...its open place left open', every.intersection(box(*hollow)).area < 1e-6, every.intersection(box(*hollow)).area)
    shape = Polygon(AREAS[i][0], AREAS[i][1])
    check('2. ...together the area', shape.difference(every).area < 1e-6 and abs(every.area - shape.area) < 1e-6, (every.area, shape.area))
check('1. a round area is its box, whole', [len(b) for i_, _l, _la, b in got if i_ == 4] == [1], [r for r in got if r[0] == 4])
check('1. an area with a nick no lane goes into, too', [b for i_, _l, _la, b in got if i_ == 5] == [[(40.0, 0.0, 44.0, 4.0)]], [r for r in got if r[0] == 5])
slabs = [b for i_, _l, _la, bxs in got if i_ == 6 for b in bxs]
check('2b. a sparse part is cut into slabs a lane pitch deep', len(slabs) > 1 and max(b[3] - b[1] for b in slabs) <= PMIN + 1e-9, slabs)
check("3. the area's routing layers, in the routing layers' order", all(la == ['F.Cu', 'In2.Cu', 'B.Cu'] for i_, _l, la, _b in got if i_ == 2))
check('4. an area on no routing layer is left out', {i_ for i_, *_r in got} == {0, 2, 3, 4, 5, 6}, sorted({i_ for i_, *_r in got}))
check("4. ...and the others keep the audit's index in their names", all(lab.split(':')[0] == f'keepout K{i_}' for i_, lab, _la, _b in got), None)

src = {f: open(os.path.join(ROOT, 'awx', f)).read() for f in ('whole_passages.py', 'whole_geo.py', 'whole_ctx.py', 'whole_solve.py')}
check('5. the census reads keepout_pieces', 'in keepout_pieces(ctx.pcb, self.LAYN, self.PMIN)' in src['whole_passages.py'])
check("5. the frame geometry holds them as islands of its static copper",
      'keepout_pieces(ctx.pcb, LNAME, P_MIN)' in src['whole_geo.py'] and 'ISL.setdefault((lab_, frozenset(F(L_) for L_ in la_))' in src['whole_geo.py'])
check("5. the solve's regions hold them where they stand on some layers only",
      'keepout_pieces(ctx.pcb, LAYN, pitch)' in src['whole_ctx.py'] and 'if len(ls_) == NL:' in src['whole_ctx.py'])
check("5. the solve keeps a change's place a via's reach off them", "via cuts at the board\\'s keep-out areas" in src['whole_solve.py'])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
raise SystemExit(1 if BAD else 0)
