#!/usr/bin/env python3
"""A free space with no room at all is an EMPTY mesh, not an error (awx/whole_embed.py: Mesh).

  python3 tests/test_622_embed_mesh_empty.py

The embedding cuts each free space into triangles. A pair's via is fitted in a space of its own -- the board less
every fixed copper's box grown by the via and its straight runs (dive_space) -- and where fixed copper takes every
place of a heading that space is empty. Its reader asks `len(m.T)` and tries the next heading; the mesh itself
raised first, its arrays built unshaped from empty lists (`V[T].mean(axis=1)` on a one-dimensional array), and the
whole loop of a few lanes planned again among laid copper ended there.

1. an empty space: no triangles, no points, every array of its own shape (T n x 3, V n x 2, N n x 3, cen n x 2);
2. ...and asked where a point is: in no triangle;
3. a square: two triangles, each counter-clockwise, neighbours of each other across their shared edge;
4. two squares apart: two pieces (comp), no way from one to the other;
5. a convex hull meets none of a layer's boxes (whole_passages.box_in) where the shapes themselves say so, and else the one it names: hulls of a
   run's stretches, a straight one's widened line, boxes whose sides and corners the hull just touches; one found before asked first.
"""
import ast
import os
import sys

import numpy as np
import shapely
from shapely.geometry import Polygon, box

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import constrained_triangles as _cdt  # noqa: E402
import whole_passages  # noqa: E402

SRC = open(os.path.join(ROOT, 'awx', 'whole_embed.py')).read()
BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def mesh_class():
    """the Mesh class alone, out of the script (importing it builds a board's whole embedding)"""
    cls = [n for n in ast.parse(SRC).body if isinstance(n, ast.ClassDef) and n.name == 'Mesh']
    if not cls:
        raise SystemExit('BROKEN TEST: awx/whole_embed.py has no class Mesh')
    ns = {'np': np, 'shapely': shapely, '_cdt': _cdt, 'collections': __import__('collections'),
          'heapq': __import__('heapq'), 'math': __import__('math')}
    exec(compile(ast.Module(body=cls, type_ignores=[]), 'whole_embed.py', 'exec'), ns)
    return ns['Mesh']


Mesh = mesh_class()

# 1. an empty space
try:
    m = Mesh(Polygon())
    err = None
except Exception as ex:      # noqa: BLE001 -- the failure this test is for
    m, err = None, f'{type(ex).__name__}: {ex}'
check('1. an empty space builds a mesh', m is not None, err)
if m is not None:
    check('1. ...with no triangles', len(m.T) == 0, len(m.T))
    check('1. ...its arrays shaped', m.T.shape == (0, 3) and m.V.shape == (0, 2) and m.N.shape == (0, 3)
          and m.cen.shape == (0, 2), (m.T.shape, m.V.shape, m.N.shape, m.cen.shape))
    # 2. asked where a point is
    check('2. a point is in no triangle of it', list(m.locate([(0.0, 0.0)])) == [-1], list(m.locate([(0.0, 0.0)])))
try:
    m2 = Mesh(box(0, 0, 1, 1).difference(box(-1, -1, 2, 2)))
    check('1. ...and a space every place of which is taken: empty', len(m2.T) == 0, len(m2.T))
except Exception as ex:      # noqa: BLE001
    check('1. ...and a space every place of which is taken: empty', False, f'{type(ex).__name__}: {ex}')

# 3. a square
m = Mesh(box(0, 0, 1, 1))
check('3. a square: two triangles', len(m.T) == 2, len(m.T))
ccw = all((m.V[t[1]][0] - m.V[t[0]][0]) * (m.V[t[2]][1] - m.V[t[0]][1])
          - (m.V[t[1]][1] - m.V[t[0]][1]) * (m.V[t[2]][0] - m.V[t[0]][0]) > 0 for t in m.T)
check('3. ...each counter-clockwise', ccw)
check('3. ...neighbours across their shared edge', sorted(int(x) for x in m.N.ravel() if x >= 0) == [0, 1], m.N.tolist())
check('3. ...a point inside it is in one of them', m.locate([(0.5, 0.25)])[0] >= 0)

# 4. two squares apart
m = Mesh(box(0, 0, 1, 1).union(box(3, 0, 4, 1)))
check('4. two squares apart: two pieces', len(set(m.comp.tolist())) == 2, m.comp.tolist())

# 5. the hull of a stretch and the layer's boxes
rng, wrong, met = np.random.default_rng(622), [], 0
for turn in range(1500):
    at, half = rng.uniform(0, 40, (rng.integers(1, 300), 2)), rng.uniform(0.05, 0.6, 2)
    line = rng.uniform(0, 35, 2) + rng.uniform(0, rng.uniform(0.01, 9), (rng.integers(2, 30), 2)) * (1, rng.choice((1, 0.1, 0)))
    if turn % 3 == 0:                       # (on one lattice: what touches, touches)
        at, half, line = np.round(at, 1), np.round(half, 1) + 0.1, np.round(line, 1)
    tree = shapely.STRtree(shapely.box(*(at - half).T, *(at + half).T))
    hull = shapely.convex_hull(shapely.multipoints(line))
    hull = hull if hull.geom_type == 'Polygon' else hull.buffer(1e-4)
    want = not len(tree.query(hull, predicate='intersects'))
    met += not want
    last = int(rng.integers(len(tree.geometries))) if turn % 2 else None
    got = whole_passages.box_in(hull, tree, last)
    wrong += [] if (got is None) == want and (got is None or shapely.intersects(hull, tree.geometries[got])) else [turn]
check('5. a hull clear of the boxes, as the shapes themselves say', not wrong and 300 < met < 1200, (wrong[:5], met))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
