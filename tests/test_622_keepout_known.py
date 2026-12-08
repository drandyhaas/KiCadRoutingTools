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

1. an area that fills more than half its box is that box, whole;
2. a sparser shape is cut into slabs a lane pitch deep, none over its hollow, together covering its copper-free area;
3. the layers are the area's routing layers, in the routing layers' own order;
4. an area on no routing layer is left out, and the others keep the audit's index for them;
5. the census, the frame geometry, the solve's regions and its via cuts all read keepout_pieces or the audit's areas.
"""
import os
import sys
import types

import numpy as np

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
AREAS = [(SQUARE, [], {'F.Cu'}, None),
         (np.array([(20.0, 0.0), (21.0, 0.0), (21.0, 1.0), (20.0, 1.0)]), [], {'User.1'}, None),
         (RING, [HOLE], {'In2.Cu', 'F.Cu', 'B.Cu'}, None)]
stub = types.ModuleType('plan_audit')                 # (the audit's reading of the board's areas, given)
stub.keepout_areas = lambda pcb, layers: AREAS
sys.modules['plan_audit'] = stub
import whole_passages as wp  # noqa: E402

LAYN = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
PMIN = 0.25
got = wp.keepout_pieces(None, LAYN, PMIN)
by = {lab: (i, la, bxs) for i, lab, la, bxs in got}

check('1. a blob is its box, whole', by.get('keepout K0', (None, None, None))[2] == [(0.0, 0.0, 2.0, 2.0)], by.get('keepout K0'))
ring = by.get('keepout K2')
check('2. a sparse shape is cut into slabs', ring is not None and len(ring[2]) > 4, ring and len(ring[2]))
if ring:
    deep = max(b[3] - b[1] for b in ring[2])
    check('2. ...each a lane pitch deep at most', deep <= PMIN + 1e-9, deep)
    over = [b for b in ring[2] if b[0] >= 10.5 - 1e-9 and b[2] <= 13.5 + 1e-9 and b[1] >= 0.5 - 1e-9 and b[3] <= 3.5 + 1e-9]
    check('2. ...none over its hollow', not over, over[:2])
    area = sum((b[2] - b[0]) * (b[3] - b[1]) for b in ring[2])
    check('2. ...together its area', abs(area - (16.0 - 9.0)) < 1e-6, area)
    check("3. the area's routing layers, in the routing layers' order", ring[1] == ['F.Cu', 'In2.Cu', 'B.Cu'], ring[1])
check('4. an area on no routing layer is left out', 'keepout K1' not in by and len(got) == 2, sorted(by))
check("4. ...and the others keep the audit's index", by.get('keepout K0', (None,))[0] == 0 and by.get('keepout K2', (None,))[0] == 2,
      [(lab, v[0]) for lab, v in by.items()])

src = {f: open(os.path.join(ROOT, 'awx', f)).read() for f in ('whole_passages.py', 'whole_geo.py', 'whole_ctx.py', 'whole_solve.py')}
check('5. the census reads keepout_pieces', 'in keepout_pieces(ctx.pcb, self.LAYN, self.PMIN)' in src['whole_passages.py'])
check("5. the frame geometry holds them as islands of its static copper",
      'keepout_pieces(ctx.pcb, LNAME, P_MIN)' in src['whole_geo.py'] and 'ISL.setdefault((lab_, frozenset(F(L_) for L_ in la_))' in src['whole_geo.py'])
check("5. the solve's regions hold them where they stand on some layers only",
      'keepout_pieces(ctx.pcb, LAYN, pitch)' in src['whole_ctx.py'] and 'if len(ls_) == NL:' in src['whole_ctx.py'])
check("5. the solve keeps a change's place a via's reach off them", "via cuts at the board\\'s keep-out areas" in src['whole_solve.py'])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
raise SystemExit(1 if BAD else 0)
