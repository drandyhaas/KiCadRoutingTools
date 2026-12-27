#!/usr/bin/env python3
"""The dozen best poses of a pair's end are the dozen a look at every pose gives (awx/end_poses.py).

  python3 tests/test_622_end_poses.py

A pair's lay asks each end for its best poses: some 1300 of them are in reach, and the legs of every one were drawn and
measured for the twelve it keeps, nine tenths of the lay's time. EndPoses draws only those whose least length leaves them
among the best. Here every pose is looked at, one by one, as the lay did it, and the two are laid side by side -- on made
ends: tips on the grid, off it, and a hair off it; an escape in each of the eight directions, a hair and far beside them;
copper of the board and laid copper round them; a smooth line through it.

1. no pose has shorter legs than its least says, and one that has legs has a least;
2. the dozen is the same, in the same order, to the last digit of the legs -- and so is any other number, and the best
   three of each heading alone; equals, where the end is its own mirror image, are in the same order;
3. few are drawn for it;
4. a second look at the same end, other copper laid round it since, draws none again it has drawn, and is right too;
5. no point of a leg lies farther from the tips than `farthest` says (the lay looks no farther for copper).
"""
import math
import os
import random
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router')]
import end_poses as EP  # noqa: E402
import pairs  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def plain(c, kept=None):
    """every pose of case c, looked at one after another: [(length, cell, heading, record, rank)], the best first"""
    n = math.hypot(*c.esc)
    e = (c.esc[0] / n, c.esc[1] / n)
    m = pairs.mid(*c.tips)
    out = []
    for i, j in c.cells:
        x, y = i * c.grid, j * c.grid
        if (x - m[0]) * e[0] + (y - m[1]) * e[1] < max(c.setback, c.grid) or math.hypot(x - m[0], y - m[1]) > c.reach:
            continue
        for k in range(8):
            u = EP.unit(k)
            if u[0] * e[0] + u[1] * e[1] < -1e-9:
                continue
            c.looked += 1
            legs = pairs.end_legs(c.tips, e, (x - u[0] * c.setback, y - u[1] * c.setback), u, c.half, c.apart, c.grid, c.reach)
            if legs is None:
                continue
            full = [list(p) + ([(p[-1][0] + u[0] * c.setback, p[-1][1] + u[1] * c.setback)] if c.setback > 0 else []) for p in legs]
            long = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for p in full for a, b in zip(p, p[1:]))
            c.drawn[(i, j, k)] = long, full
            if not all(c.fixed(p, leg) for leg, p in enumerate(full)) or not all(c.placed(p) for p in full):
                continue
            out.append((long, (i, j), k, {'pose': [x, y], 'heading': [u[0], u[1]], 'layer': 'F.Cu', 'legs': [[list(q) for q in p] for p in legs],
                                          'handover': [list(p[-1]) for p in legs]}, long + 2.0 * c.off(x, y)))
    out.sort(key=lambda o: (o[4], *o[:3]))
    return out


def ends(c, kept):
    return EP.EndPoses(c.tips, c.esc, 'F.Cu', c.cells, c.grid, c.half, c.apart, c.setback, c.reach, c.off, c.fixed, c.placed, kept)


def case(rnd, number):
    """a pair's end: number 0 to 7 its own mirror image, an escape in each of the eight directions"""
    grid, half = 0.05, rnd.choice((0.115, 0.15))
    gap, turn = rnd.choice((0.2, 0.3, 0.46)), number % 8 * math.pi / 4
    if number >= 8 and number % 3 == 0:
        turn += rnd.choice((-1, 1)) * rnd.choice((2e-4, 0.004, 0.2, 0.5))
    mid = (rnd.randint(200, 240) * grid, rnd.randint(200, 240) * grid)
    if number >= 8:
        mid = tuple(v + rnd.choice((0.0, 3e-5, 7e-5, 0.0123, rnd.uniform(0, grid))) for v in mid)
    ux, uy = round(math.cos(turn), 12), round(math.sin(turn), 12)
    tips = [(mid[0] - s * uy * gap / 2, mid[1] + s * ux * gap / 2) for s in ((1, -1) if number % 2 else (-1, 1))]
    reach = rnd.uniform(0.6, 0.85)
    ci, cj, r = round(mid[0] / grid), round(mid[1] / grid), int(reach / grid) + 2
    cells = [(ci + a, cj + b) for a in range(-r, r + 1) for b in range(-r, r + 1) if number < 8 or rnd.random() < 0.85]
    line = [mid, (mid[0] + ux * 3, mid[1] + uy * 3)] if number < 8 else \
        [mid, (mid[0] + ux * 0.4 + rnd.uniform(-0.2, 0.2), mid[1] + uy * 0.4 + rnd.uniform(-0.2, 0.2)), (mid[0] + ux * 3, mid[1] + uy * 3)]

    def copper(many):
        if number < 8:
            return []
        got = []
        for _ in range(many):
            a, d, w = turn + rnd.uniform(-1.2, 1.2), rnd.uniform(0.35, 1.0), rnd.uniform(0, math.pi)
            p = (mid[0] + d * math.cos(a), mid[1] + d * math.sin(a))
            got.append((p, (p[0] + 0.25 * math.cos(w), p[1] + 0.25 * math.sin(w))))
        return got
    c = types.SimpleNamespace(tips=tips, esc=(ux, uy), grid=grid, half=half, apart=2 * half - 0.02, setback=0.1 if number % 5 == 4 else 0.0, reach=reach, cells=cells, drawn={}, looked=0)
    clear = lambda of: lambda p, *_leg: all(pairs.poly_dist(p, s) >= 0.12 for s in of)      # noqa: E731
    c.off = lambda x, y: pairs.poly_dist([(x, y)] * 2, line)
    c.fixed, c.placed, c.later = clear(copper(3)), clear(copper(2)), clear(copper(4))
    return c


rnd = random.Random(11)
C = [case(rnd, i) for i in range(32)]
real = pairs.end_legs
drew = [0]


def counted(*a):
    drew[0] += 1
    return real(*a)


over, none, best, many, heads, equal, again, wrong, far = [], [], [], [], [], 0, 0, [], []
asked = looked = legged = 0
for number, c in enumerate(C):
    P = plain(c)
    looked += c.looked
    legged += len(c.drawn)
    pairs.end_legs, drew[0], kept = counted, 0, {}
    E = ends(c, kept)
    got = E.best(12)
    asked += drew[0]
    if got != P[:12]:
        best.append(number)
    at = {cell: a for a, cell in enumerate(E.cells)}
    for (i, j, k), (long, full) in c.drawn.items():
        least = float(E.least[k][at[(i, j)]]) - 2.0 * c.off(i * c.grid, j * c.grid)
        if least > long:
            over.append((number, i, j, k, least - long))
        if least == math.inf:
            none.append((number, i, j, k))
        m = pairs.mid(*c.tips)
        if max(math.dist(q, m) for p in full for q in p) > EP.farthest(c.tips, c.half, c.setback, c.reach) + 1e-9:
            far.append((number, i, j, k))
    if E.best(3) != P[:3] or E.best(100000) != P:
        many.append(number)
    for h in range(8):
        if E.best(3, h) != [p for p in P if p[2] == h][:3]:
            heads.append((number, h))
    equal += sum(a[4] == b[4] for a, b in zip(P[:12], P[1:12]))
    # ---- laid copper since
    c.placed, drew[0] = c.later, 0
    fresh = ends(c, kept).best(12)
    again += drew[0]
    pairs.end_legs = real
    if fresh != plain(c)[:12]:
        wrong.append(number)

check(f'1. {len(C)} ends, {legged} poses with legs of {looked}: none shorter than its least', not over, over[:3])
check('1. ...and each of them has a least', not none, none[:3])
check('2. the dozen best are those of a look at every pose, in its order', not best, best)
check('2. ...the best three, and all of them', not many, many)
check('2. ...and the best three of each heading alone', not heads, heads[:5])
check('2. ...equals among them, in the same order', equal >= 8, equal)
check('3. one pose in three is drawn for the dozen, no more', 12 * len(C) <= asked < looked / 3, (asked, looked))
check('4. another look, other copper laid since: right', not wrong, wrong)
check('4. ...and what was drawn is not drawn again', again == 0, again)
check('5. no point of a leg farther from the tips than said', not far, far[:3])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
