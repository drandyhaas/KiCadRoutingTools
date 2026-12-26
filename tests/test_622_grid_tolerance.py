#!/usr/bin/env python3
"""A ball a few nanometres off its grid has the menu a ball on the grid has (awx/escape_moves.py: enumerate_moves, ON_LINE).

  python3 tests/test_622_grid_tolerance.py

An array's box and its lattice lines are its balls' coordinates, and a board's balls stand a few nanometres off their
grid. A ball's own coordinate was tested against those lines to the nanometre: 2 nm outward, the line along the box's
edge was "outside" it and gone from that ball's menu -- one exit the fewer than its neighbours on the grid had -- and
2 nm inward, a point ON the box's edge was "inside" it. A ball on a line of its array is on it within the chain's
point tolerance (escape_moves.ON_LINE, the relayer's TOL).

A square array on synthetic geometry, every track and via clear; one ball moved off its grid by 0, 1, 2, 5, 11 and
200 nm either way.

1. enumerate_moves: a ball next to the box's edge, on it, and inside the array: one menu at every offset;
2. one tolerance in every module, and no test of the array's box at a nanometre left.
"""
import os
import re
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402
_rules.install_defaults()
import escape_moves as em  # noqa: E402
import escape_plan as ep  # noqa: E402
import relayer  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


P = 0.8
XS = [10 + P * i for i in range(6)]
YS = [20 + P * i for i in range(6)]
GRID = em.Grid(xs=XS, ys=YS, pitch_x=P, pitch_y=P, bbox=(XS[0], YS[0], XS[-1], YS[-1]))
NM = (0, 1, -1, 2, -2, 5, -5, 11, -11, 200, -200)


def pad(x, y):
    return types.SimpleNamespace(global_x=x, global_y=y, net_name='N1', net_id=1, layers=['F.Cu'], pad_number='A1',
                                 size_x=0.4, size_y=0.4, drill=0, pad_type='smd', shape='circle', component_ref='U1')


def sig(moves, x0, y0):
    """the moves by kind, face, layer and exit, the exit from the ball's place on the grid to ten microns (the
    lines here stand a tenth of a millimetre and more apart, the offsets tried a fifth of a micron at most)"""
    return sorted((m.kind, m.direction, m.layer, round(m.exit_pt[0] - x0, 2) + 0.0, round(m.exit_pt[1] - y0, 2) + 0.0)
                  for m in moves)


def same(build):
    """whether `build(offset in mm)` gives one menu at every offset, and that menu"""
    got = {nm: build(nm * 1e-6) for nm in NM}
    return all(g == got[0] for g in got.values()), got[0], {nm: len(g) for nm, g in got.items()}


# 1. enumerate_moves
def menu(grid, x, y, **kw):
    def build(off):
        return sig(em.enumerate_moves(pad(x + off, y), grid, ['F.Cu', 'B.Cu'], lambda a, b, L: True,
                                      lambda q, L: True, **kw), x, y)
    return build


for col, name in ((-2, 'next to the box\'s edge'), (-1, 'on the box\'s edge'), (2, 'inside the array')):
    ok, m0, n = same(menu(GRID, XS[col], YS[2]))
    check(f'1. a pad {name} of a full array: one menu at every offset', ok and len(m0) > 0, n)

# 2. one tolerance
check('2. one tolerance: the relayer\'s, in each module', em.ON_LINE == relayer.TOL == ep._END_TOL)
left = []
for f in ('escape_plan.py', 'escape_moves.py'):
    for i, ln in enumerate(open(os.path.join(ROOT, 'awx', f)), 1):
        if re.search(r'\b(x0|x1|y0|y1|lo|hi|lo_c|hi_c)\b *[-+] *(h *[-+] *)?1e-[6-9]', ln) or \
                re.search(r'\((x0|y0|lo_c) < [^<]+ < (x1|y1|hi_c)\b', ln):
            left.append(f'{f}:{i}')
check('2. no test of the array\'s box at a nanometre left in the escapes\' modules', not left, left)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
