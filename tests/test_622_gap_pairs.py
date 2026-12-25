#!/usr/bin/env python3
"""The geometry's static sides measure the gaps between the islands some lane meets both of, and no others
(awx/corridor.py: gap_pairs, Spine.boxes; awx/whole_geo.py's static sides).

  python3 tests/test_622_gap_pairs.py

A gap holds the lanes told to pass between its two islands, and a lane that meets only one of them never is. Every pair
of a field's thousands of via rings and track pieces was measured all the same, one by one: most of the time a bus's
geometry took. What is asked now is held here to the plain loops it replaces, kept in this file:

1. gap_pairs, across the lanes and along them: the plain loops' pairs in the plain loops' order, those left out that
   no lane meets both of -- on strewn boxes from a fixed seed, with pairs found, pairs a third island stands
   between, and pairs no lane meets;
2. ...with one lane at every island: the plain loops' own list;
3. ...a pair no lane meets both of moves nothing: push_along makes the same moves of the short list as of the whole;
4. ...nor does it make a row: rows_met reads the same rows of the neighbours some lane meets both of;
5. Spine.boxes: a box's corners projected with all the others are the corners projected one by one, bit for bit, on
   a spine with corners;
6. the geometry asks both.
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
try:
    import corridor
except ImportError as e:
    print(f'SKIP: {e}')
    sys.exit(77)

BAD = []
N = [0]


def check(what, got, want=True):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


def plain(box, win, across):
    """([(a, b)] the pairs of the loops that measured every island with every other, how many a third stood between)"""
    out, between = [], 0
    for a in box:
        for b in box:
            (sa, ea, la, ha), (sb, eb, lb, hb) = box[a], box[b]
            if across:
                lo, hi = max(sa, sb), min(ea, eb)
                if a == b or hi <= lo or lb + hb <= la + ha or lb - ha >= win:
                    continue
                third = any(c not in (a, b) and box[c][0] < hi and box[c][1] > lo and box[c][2] >= ha - 1e-9
                            and box[c][3] <= lb + 1e-9 for c in box)
            else:
                if a == b or sb <= ea or sb - ea >= win:
                    continue
                lo, hi = max(la, lb), min(ha, hb)
                if hi <= lo:
                    continue
                third = any(c not in (a, b) and box[c][0] >= ea - 1e-9 and box[c][1] <= sb + 1e-9 and box[c][2] < hi
                            and box[c][3] > lo for c in box)
            between += third
            if not third:
                out.append((a, b))
    return out, between


def strewn(rnd, n):
    """{island: its box} of n small boxes in a strip, some of them touching or one in the other"""
    box = {}
    for i in rnd.sample(range(10 * n), n):          # (the islands' numbers in no order of their own)
        s, o = rnd.choice((rnd.uniform(0, 12), round(rnd.uniform(0, 12), 1))), rnd.choice((rnd.uniform(0, 4), round(rnd.uniform(0, 4), 1)))
        box[i] = (s, s + rnd.choice((0.0, 0.3, rnd.uniform(0.1, 2.0))), o, o + rnd.choice((0.0, 0.3, rnd.uniform(0.1, 1.0))))
    return box


rnd = random.Random(622)
wrong, found, thirds, unmet, whole = {True: 0, False: 0}, {True: 0, False: 0}, {True: 0, False: 0}, 0, 0
moves = moved = 0
rows_wrong = rows_seen = 0
for _ in range(60):
    box, lanes = strewn(rnd, rnd.randint(2, 45)), [f'n{i}' for i in range(rnd.randint(1, 6))]
    who = {i: [n for n in lanes if rnd.random() < 0.35] for i in box}
    for across in (True, False):
        every, between = plain(box, 2.0, across)
        met = [(a, b) for a, b in every if set(who[a]) & set(who[b])]
        wrong[across] += corridor.gap_pairs(box, who, 2.0, across) != met
        found[across] += len(met)
        thirds[across] += between
        unmet += len(every) - len(met)
        whole += corridor.gap_pairs(box, {i: ['n'] for i in box}, 2.0, across) != every
    # 3. the moves of push_along, by either list: each lane on a side of the islands it meets, in one order
    side = {(n, i): rnd.choice((-1, 1)) for i in box for n in who[i]}
    order = lanes[:]
    rnd.shuffle(order)
    gap = {}
    every = plain(box, 2.0, False)[0]
    for q in every:
        gap[q] = rnd.uniform(0.0, 0.6)
    push = lambda some: corridor.push_along(                                                    # noqa: E731
        [(a, b, gap.get((a, b), 0.3)) for a, b in some], sorted(lanes), lambda n, i: side.get((n, i)), lambda i: order,
        lambda n, i, sd: (len(n) + i % 7) * 0.1 * sd, lambda n, i, sd: (i + len(who[i])) % 5 == 0,
        lambda ls: 0.2 * len(ls), set())
    a_, b_ = push(every), push(corridor.gap_pairs(box, who, 2.0, False))
    moves += a_ != b_
    moved += len(a_)
    # 4. the rows of the islands near each other
    isl = list(box)
    near, short = {i: [] for i in isl}, {i: [] for i in isl}
    for x, a in enumerate(isl):
        for b in isl[x + 1:]:
            if rnd.random() < 0.25:
                on = {rnd.choice('FB')} | ({'F'} if rnd.random() < 0.5 else set())
                for u, v in ((a, b), (b, a)):
                    near[u].append((v, on))
                    if set(who[a]) & set(who[b]):
                        short[u].append((v, on))
    for n in lanes:
        m = {i: {rnd.choice('FB')} for i in isl if n in who[i]}
        if m:
            r = corridor.rows_met(m, near)
            rows_wrong += r != corridor.rows_met(m, short)
            rows_seen += len(r)
check('1. across the lanes: the plain loops\' pairs, less those no lane meets both of', wrong[True], 0)
check('1. along the lanes: the same', wrong[False], 0)
check('1. ...some found, some with a third island between, some no lane meets',
      min(found[True], found[False]) > 50 and min(thirds[True], thirds[False]) > 50 and unmet > 100)
check('2. one lane at every island: every pair of the plain loops', whole, 0)
check('3. push_along makes the same moves of the short list', moves, 0)
check('3. ...and makes some', moved > 20)
check('4. rows_met reads the same rows of the short list', rows_wrong, 0)
check('4. ...and reads some', rows_seen > 20)
check('4. no island at all: no pair', corridor.gap_pairs({}, {}, 2.0, True), [])

sp = corridor.Spine([(10.0, 10.0), (31.7, 10.0), (40.2, 18.5), (40.2, 33.3), (28.1, 45.4)])
rects = [(x, y, x + rnd.uniform(0.0, 3.0), y + rnd.uniform(0.0, 3.0), 'F', 'a part')
         for x, y in ((rnd.uniform(0, 60), rnd.uniform(0, 60)) for _ in range(400))]
one = []
for x0, y0, x1, y1, *_ in rects:
    so = [sp.project_pt(p) for p in ((x0, y0), (x0, y1), (x1, y0), (x1, y1))]
    one.append((min(q[0] for q in so), max(q[0] for q in so), min(q[1] for q in so), max(q[1] for q in so)))
check('5. every box as its corners one by one, bit for bit', sp.boxes(rects) == one)
check('5. no box: none', sp.boxes([]), [])

GEO = open(os.path.join(ROOT, 'awx', 'whole_geo.py'), encoding='utf-8').read()
check('6. the geometry asks both', '_cor.gap_pairs(' in GEO and "['sp'].boxes(STATIC)" in GEO)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
