#!/usr/bin/env python3
"""A pair's search by what the ground leaves to its target (grid_router.PoseGuide), and a pose of its own for each thing it may do next.

  python3 tests/test_pair_by_the_ground.py

A board of cells, 400 by 240 on two layers, its rim blocked; a pair's middle line from one side to the other.

1. WHAT IS LEFT: in empty ground the way in straight and 45-degree steps; behind a wall the way round its end, to within a block;
2. a cell in a closed chamber: no way; a wall of one layer from side to side: a via there and back, at their price, if the pair's two vias fit somewhere,
   and no way where only one would; two free cells of a block that do not touch join nothing;
3. THE SEARCH that goes by it: a deep pocket across the straight way, open to where it comes from: found in less than half the steps, as long to a
   twentieth, with no more turns; and a way where the other search ends at its budget;
4. A POSE OF ITS OWN FOR EACH THING IT MAY DO NEXT: small grounds of a few blocks each, made by chance: a way on 390 of 400 at the least (368, when a pose met on the way
   out of a turn kept out the one that came straight).
"""
import os
import random
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [TESTS, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
import rust_alloc  # noqa: E402,F401
from grid_router import GridObstacleMap, PoseGuide, PoseRouter  # noqa: E402

BAD = []
W, H, VIA = 400, 240, 200000


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f'  ({detail})' if detail and not cond else ''))
    if not cond:
        BAD.append(name)


def board(*walls, w=W, h=H, vias=()):
    """the map: WALLS (x0, y0, x1, y1, layer), ends counted; VIAS: boxes where no via may stand"""
    m = GridObstacleMap(2)
    for x0, y0, x1, y1, layer in (*walls, *((x0, y0, x1, y1, q) for q in (0, 1) for x0, y0, x1, y1 in
                                            ((-9, -9, w + 9, -1), (-9, h + 1, w + 9, h + 9), (-9, -9, -1, h + 9), (w + 1, -9, w + 9, h + 9)))):
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                m.add_blocked_cell(x, y, layer)
    for x0, y0, x1, y1 in vias:
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                m.add_blocked_via(x, y)
    return m


def router(**kw):
    return PoseRouter(**{**dict(via_cost=VIA, h_weight=2.0, turn_cost=3000, min_radius_grid=4.0, diff_pair_spacing=6, max_turn_units=8), **kw})


def near(a, b, off=6000):
    return a is not None and abs(a - b) <= off


def main():
    r = router()
    print('1. what is left')
    m = board()
    g = PoseGuide(W, 120, 0, 0, 120, 0)
    check('straight on', near(g.left(r, m, 0, 120, 0), 400_000), g.left(r, m, 0, 120, 0))
    check('...with a stretch at 45 degrees', near(g.left(r, m, 0, 20, 0), 300_000 + 100 * 1414), g.left(r, m, 0, 20, 0))
    m = board((200, 0, 212, 200, 0), vias=[(0, 0, W, H)])
    g = PoseGuide(W, 20, 0, 0, 20, 0)
    way = (200 + 188) * 1000 + 2 * 181 * 1414 - 2 * 181 * 1000 + 12 * 1000           # (to the wall's end at 45 degrees, past it, and back)
    check('round the end of a wall', near(g.left(r, m, 0, 20, 0), way, 12000), (g.left(r, m, 0, 20, 0), way))

    print('2. no way, and a via')
    m = board((100, 100, 160, 103, 0), (100, 157, 160, 160, 0), (100, 100, 103, 160, 0), (157, 100, 160, 160, 0), vias=[(0, 0, W, H)])
    g = PoseGuide(W, 120, 0, 130, 130, 0)
    check('none out of a closed chamber', g.left(r, m, 130, 130, 0) is None)
    check('...and the one beside it as ever', near(g.left(r, m, 300, 120, 0), 100_000), g.left(r, m, 300, 120, 0))
    wall = (200, 0, 212, H, 0)
    m = board(wall)
    g = PoseGuide(W, 120, 0, 0, 120, 0, 6)
    check('through the other layer, two vias', near(g.left(r, m, 0, 120, 0), 400_000 + 2 * VIA), g.left(r, m, 0, 120, 0))
    # (no room for two vias six cells either side of the middle: strips where one may stand, nine cells wide)
    strips = [(0, y, W, y + 8) for y in range(0, H, 10)] + [(x, 0, x + 8, H) for x in range(0, W, 10)]
    m = board(wall, vias=strips)
    one, two = PoseGuide(W, 120, 0, 0, 120, 0), PoseGuide(W, 120, 0, 0, 120, 0, 6)
    check('...where the pair has room for both, and not only one', one.left(r, m, 0, 120, 0) is not None and two.left(r, m, 0, 120, 0) is None,
          (one.left(r, m, 0, 120, 0), two.left(r, m, 0, 120, 0)))
    # (the wall open at one cell on the one side and at another, in the same block, on the other)
    m = board((200, 0, 201, 119, 0), (200, 121, 201, H, 0), (202, 0, 203, 122, 0), (202, 124, 203, H, 0), vias=[(0, 0, W, H)])
    check('two free cells of a block that do not touch join nothing', PoseGuide(W, 120, 0, 0, 120, 0).left(r, m, 0, 120, 0) is None)
    m = board((200, 0, 201, 119, 0), (200, 121, 201, H, 0), (202, 0, 203, 120, 0), (202, 122, 203, H, 0), vias=[(0, 0, W, H)])
    check('...those that touch at a corner do', near(PoseGuide(W, 120, 0, 0, 120, 0).left(r, m, 0, 120, 0), 400_000), PoseGuide(W, 120, 0, 0, 120, 0).left(r, m, 0, 120, 0))

    print('3. the search by it')
    m = board((300, 30, 312, 210, 0), (80, 30, 299, 42, 0), (80, 198, 299, 210, 0), vias=[(0, 0, W, H)])
    ends = (0, 120, 0, 0, W, 120, 0, 0)
    for x, y in ((0, 120), (W, 120)):
        m.add_source_target_cell(x, y, 0)
    a, n, _ = r.route_pose(m, *ends, 4_000_000)
    b, k, _ = r.route_pose(m, *ends, 4_000_000, guide=PoseGuide(W, 120, 0, 0, 120, 0, None, 1.3))
    turns = lambda p: sum(u[2] != v[2] for u, v in zip(p, p[1:]))          # noqa: E731
    check('less than half the steps', a and b and k * 2 < n, (n, k))
    check('...as short, with as few turns', a and b and len(b) <= 1.05 * len(a) and turns(b) <= turns(a), a and b and (len(a), len(b), turns(a), turns(b)))
    check('...and a way where the other ends at its budget', r.route_pose(m, *ends, n // 2)[0] is None
          and r.route_pose(m, *ends, n // 2, guide=PoseGuide(W, 120, 0, 0, 120, 0, None, 1.3))[0] is not None)

    print('4. a pose of its own for each thing it may do next')
    found = 0
    for seed in range(400):
        rnd, w, h = random.Random(seed), 60, 40
        walls = []
        for _ in range(rnd.randint(3, 9)):
            x, y, a, b = rnd.randint(8, 48), rnd.randint(0, 36), rnd.randint(1, 9), rnd.randint(1, 14)
            walls.append((x, y, x + a - 1, y + b - 1, 0))
        ys = rnd.randint(2, 38), rnd.randint(2, 38)
        m = board(*walls, w=w, h=h, vias=[(-2, -2, w + 2, h + 2)])
        for x, y in zip((0, w), ys):
            m.add_source_target_cell(x, y, 0)
        found += router(via_cost=100000, diff_pair_spacing=4, max_turn_units=4).route_pose(m, 0, ys[0], 0, 0, w, ys[1], 0, 0, 400000)[0] is not None
    check('a way on 390 of 400 small grounds', found >= 390, found)
    print(f"\n{'ALL PASS' if not BAD else 'FAILED ' + str(len(BAD)) + ': ' + '; '.join(BAD)}")
    return bool(BAD)


if __name__ == '__main__':
    sys.exit(main())
