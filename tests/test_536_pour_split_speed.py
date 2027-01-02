#!/usr/bin/env python3
"""pour_guard.PourSplitCheck (#536) does the same check for less work:

  * `_settled` intersects a kept piece with a before piece only when their
    bounds meet (shapes whose bounds do not meet share no area), and stops
    counting at two;
  * `_knockouts` keeps each track's grown shape, keyed by the exact bits of
    every value `_seg_shape` reads, so a track moved or widened IN PLACE is
    built again, never served stale.

What must hold:
  1. `_settled` answers as the all-pairs count does, on random windows of
     overlapping, touching and disjoint pieces, with and without copper;
  2. the kept shape equals a fresh `_seg_shape`, bit for bit;
  3. a track moved in place gets its new shape, not the kept one;
  4. a track widened in place gets its new shape;
  5. a different grow is a different shape;
  6. -0.0 and 0.0 are different keys (the shapes' coordinates differ in sign);
  7. the cache starts over at its bound.

    python3 tests/test_536_pour_split_speed.py
"""
import os
import random
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import shapely
from shapely import STRtree
from shapely.geometry import Point, box

from kicad_parser import Segment
from pour_guard import PourSplitCheck, _seg_shape

fails = []


def check(name, cond, detail=""):
    print(("ok   " if cond else "FAIL ") + name + (f" -- {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def settled_all_pairs(cu, layer, before, after, W, half):
    """The count as it was: every kept piece against every before piece."""
    tree = cu.tree.get(layer)
    edge = W.exterior

    def matters(g):
        return (shapely.dwithin(g, edge, 1e-4) or (
            tree is not None and len(tree.query(
                g, predicate='dwithin', distance=half)) > 0))
    kept = [g for g in after if matters(g)]
    for b in before:
        if not matters(b):
            continue
        if sum(1 for a in kept if shapely.intersection(a, b).area > 1e-9) != 1:
            return False
    return True


class _Cu:
    def __init__(self, geoms):
        self.tree = {'F.Cu': STRtree(geoms)} if geoms else {}
        self.comps = {'F.Cu': list(range(len(geoms)))}


def _apart(shapes):
    """the SHAPES as the parts of one fill are: each apart from the rest"""
    return shapely.get_parts(shapely.union_all(shapes)).tolist() if shapes else []


def _blob(rng):
    x, y = rng.uniform(0, 10), rng.uniform(0, 10)
    if rng.random() < 0.5:
        return Point(x, y).buffer(rng.uniform(0.2, 2.0), quad_segs=4)
    return box(x, y, x + rng.uniform(0.1, 3.0), y + rng.uniform(0.1, 3.0))


def test_settled():
    rng = random.Random(536)
    W = box(0.5, 0.5, 9.5, 9.5)
    n = agree = trues = 0
    for _ in range(3000):
        cu = _Cu([_blob(rng) for _ in range(rng.randint(0, 3))])
        before, after = ([_blob(rng) for _ in range(rng.randint(0, 5))] for _ in range(2))
        if rng.random() < 0.2:            # touching bounds, zero-area contact
            after.append(box(10.0, 0.0, 11.0, 1.0))
            before.append(box(9.0, 0.0, 10.0, 1.0))
        before = _apart(before)
        if rng.random() < 0.3:            # an after piece the same as a before one
            after = [g for g in after if not g.intersects(before[0])] if before else after
            after = _apart(after) + before[:1]
        else:
            after = _apart(after)
        a = settled_all_pairs(cu, 'F.Cu', before, after, W, 0.1)
        b = PourSplitCheck._settled(before, PourSplitCheck._touched(cu, 'F.Cu', before, W, 0.1), after, PourSplitCheck._touched(cu, 'F.Cu', after, W, 0.1))
        n += 1
        agree += a == b
        trues += a
    check("1. _settled answers as the all-pairs count", agree == n and 300 < trues < 2700,
          f"{agree}/{n} agree, {trues} settled")


class _Pcb:
    class board_info:
        copper_layers = ['F.Cu', 'B.Cu']
    zones = []
    segments = []
    vias = []
    footprints = {}


def _seg(x0, y0, x1, y1, w=0.2):
    return Segment(start_x=x0, start_y=y0, end_x=x1, end_y=y1, width=w,
                   layer='F.Cu', net_id=1)


def test_cache():
    chk = PourSplitCheck(_Pcb(), lambda n, L: 0.1)
    s = _seg(1.0, 1.0, 4.0, 2.0)
    g = chk._seg_shape(s, 0.15)
    check("2. the kept shape equals a fresh one, bit for bit",
          shapely.to_wkb(g) == shapely.to_wkb(_seg_shape(s, 0.15))
          and chk._seg_shape(s, 0.15) is g)
    s.end_x = 6.0
    g2 = chk._seg_shape(s, 0.15)
    check("3. a track moved in place gets its new shape",
          shapely.to_wkb(g2) == shapely.to_wkb(_seg_shape(s, 0.15))
          and g2.bounds[2] > g.bounds[2] + 1.5, f"{g2.bounds}")
    s.width = 0.5
    g3 = chk._seg_shape(s, 0.15)
    check("4. a track widened in place gets its new shape",
          shapely.to_wkb(g3) == shapely.to_wkb(_seg_shape(s, 0.15))
          and g3.area > g2.area)
    g4 = chk._seg_shape(s, 0.3)
    check("5. a different grow is a different shape",
          shapely.to_wkb(g4) == shapely.to_wkb(_seg_shape(s, 0.3))
          and g4.area > g3.area)
    z = _seg(0.0, 0.0, 0.0, 3.0)
    zn = _seg(-0.0, 0.0, -0.0, 3.0)
    gz, gzn = chk._seg_shape(z, 0.1), chk._seg_shape(zn, 0.1)
    check("6. -0.0 and 0.0 are different keys",
          gz is not gzn and shapely.to_wkb(gzn) == shapely.to_wkb(_seg_shape(zn, 0.1)))
    chk.SHAPE_CACHE = 3
    for i in range(7):
        chk._seg_shape(_seg(float(i), 0.0, float(i) + 1.0, 0.0), 0.1)
    check("7. the cache starts over at its bound", len(chk._shapes) <= 3,
          f"{len(chk._shapes)} kept")


def main():
    test_settled()
    test_cache()
    print(f"{7 - len(fails)}/7 checks passed")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
