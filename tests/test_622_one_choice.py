#!/usr/bin/env python3
"""The cheapest of all ways between two rims, found without the table of all of them (awx/one_search.py: Choice, Gap.floor).

  python3 tests/test_622_one_choice.py

Between two parts of a bus lie the ways from every edge point of the one to every one of the other, on each layer and by each change of layer, and a dozen things that each may cost: who stands
across it, how long it is beside its group, the room round the parts, what stands beside it. Worked out for all of them, some hundred thousand to each kind, that was a third of the ends' search.
A row -- all ways from one edge point -- is worked out once it can hold the least.

On gaps made at random, with every one of those things and without, a lane's and a pair's by each of its hands:
1. the least is the one that is found with every row worked out beforehand: price, kind, places, dive, and what was asked on the way -- the first time and each time again after an end has turned
   out dearer;
2. and the first time it is found from a small part of the rows;
3. what a row is said to cost at the least before it is worked out is never more than it comes to;
4. asked for the whole table afterwards (one_layer: what every layer costs at the least), it is the one that is worked out beforehand, with all that has been put on it since.
"""
import os
import random
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]
NS = types.SimpleNamespace


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


LAY = ('F', 'I', 'B')


def rim(n, x, turn, rng):
    """n points round a box beside x, in no order of the walk round it, and the place of each on that walk"""
    t = np.sort(rng.uniform(0, 4, n))
    side, u = t.astype(int), t % 1
    pts = np.array([{0: (0, a), 1: (a, 1), 2: (1, 1 - a), 3: (1 - a, 0)}[s] for s, a in zip(side.tolist(), u.tolist())]) * 8 + (x, turn)
    mix = rng.permutation(n)
    return pts[mix], t[mix] * 8


def made(seed, full):
    """(a gap, a lane, the things a Choice is given, the costs of the ends) at random: one of `full` has every one of them"""
    rng, rnd = np.random.default_rng(seed), random.Random(seed)
    na, nb, legs = int(rng.integers(30, 70)), int(rng.integers(20, 60)), 1 + seed % 2
    (pa, oa), (pb, ob) = rim(na, 0.0, 0.0, rng), rim(nb, 14.0, rng.uniform(-6, 6), rng)
    far = np.hypot(pa[:, None, 0] - pb[None, :, 0], pa[:, None, 1] - pb[None, :, 1])
    some = lambda p: full or rnd.random() < p                        # noqa: E731
    run = {L: np.where(rng.random((na, nb)) < 0.05, OS.SHUT, (0.35 * far + rng.uniform(0, 0.5, (na, nb))).round(2)) for L in LAY}
    ends = [{L: np.where(rng.random(n) < 0.2, OS.SHUT, rng.choice([0.0, 0.0, 1.0, 2.5], n)) for L in LAY} for n in (na, nb)]
    A = NS(lay=LAY, row={L: i for i, L in enumerate(LAY)}, nl=3, edge=np.arange(na))
    B = NS(lay=LAY if seed % 3 else ('B', 'I', 'F'), nl=3, edge=np.arange(nb))
    B.row = {L: i for i, L in enumerate(B.lay)}
    free = {f: rng.random((na, nb)) < 0.7 for f in ((True, True), (True, False), (False, True), (False, False))}
    change = {e: np.where(rng.random((na, nb)) < 0.3, OS.SHUT, 1.0 + (e is None)) for e in (0, 1, None)}
    room = {(La, Lb): rng.choice([0.0, 0.0, 3.0], nb) for La in LAY for Lb in LAY}
    lands, lates, asks, least_ = rng.choice([0.0, 0.5, 2.0], (3, nb)), rng.choice([0.0, 0.0, 1.0], (na, nb)), rng.choice([0.0, 0.4, 3.0], (3, na, nb)), rng.uniform(0, 1, (3, na, nb))
    told = []
    passing = NS(ask=lambda L, a, b, _asks, own, second: (told.append((L, a, b, own, second)), (float(asks[LAY.index(L), a, b]), (L, a, b)))[1]) if some(0.7) else None
    g = OS.Gap(A, B, run, lambda _lane: ends, oa, {L: ob for L in LAY}, dive=(2.0, 1.0, 12.0), short=rnd.random() < 0.3,
               free=(lambda _lane, flat: free[flat]) if some(0.6) else None, change=(lambda _lane, e: change[e]) if some(0.6) else None,
               beside={L: rng.choice([0.0, 0.3], (na, nb)) for L in LAY} if some(0.5) else None, room=NS(price=lambda _lane, Ls: room[Ls]) if some(0.5) else None, passing=passing,
               landing=(lambda _lane, L, b: float(lands[LAY.index(L), b])) if some(0.5) else None, later=(lambda _lane, Ls, a, b, at: float(lates[a, b]) + at) if some(0.5) else None)
    if some(0.3):
        g.slot = 0.25
    if some(0.4):
        g.behind = {L: np.where(rng.random(nb) < 0.7, np.nan, rng.uniform(0, 32, nb)) for L in LAY}
        g.front_b = {L: rng.random(nb) < 0.3 for L in LAY}
    if legs == 2 and some(0.5):
        g.second = run['F'] + rng.uniform(0, 0.4, (na, nb))
    n = int(rng.integers(0, 30))
    # (a bus: who stands further on at the one part stands further on at the other, and the lane asked for has its balls so too)
    nigh = lambda at, t: float(at[np.abs(at - t).argmin()])                 # noqa: E731
    standing = {L: [(nigh(oa, t), nigh(ob, t + rng.normal(0, 1)), rnd.choice((None, 2.0, 12.0)), rnd.random() < 0.1, rnd.choice((1.0, 9.0))) for t in rng.uniform(0, 32, n)] for L in LAY}
    taut = {L: [(float(rnd.choice(oa)), float(rnd.uniform(0, 32)), rnd.random() < 0.5) for _ in range(5)] for L in LAY} if g.behind is not None else None
    drawn = NS(low=lambda run_, kind, rows=slice(None): np.maximum(run_ - 5.0, 0.0) * 0.3, got=None) if some(0.5) else None
    owes = (lambda on: 0.6 * (on[0] != 'I')) if some(0.5) else None
    # (never more than is found once a way is asked: the sum of its share of that)
    at_least = (lambda L, _free, _dive, rows=slice(None): (asks[LAY.index(L)] * least_[LAY.index(L)])[rows]) if passing is not None and some(0.7) else None
    lane = NS(key='k', legs=legs)
    # (what an end costs: how far from where the lane's ball lies it comes out)
    t = rng.uniform(4, 28)
    costs = [(0.8 * np.abs(at - t)[None] + rng.uniform(0, 1, (3, len(at)))).round(1) for at in (oa, ob)]
    mates = {h: [np.where(rng.random(m) < 0.3, -1, rng.integers(0, m, m)) for m in (na, nb)] for h in ((1, 1), (-1, -1), (1, -1), (-1, 1))}
    return g, lane, (standing, taut, lambda *_a: 0.0, at_least, drawn, owes), costs, mates, told, rnd


differ, rows, over, whole = [], [], [], 0
OS.Choice.ASKS, asks_ = 3, OS.Choice.ASKS
for seed in range(160):
    said = []
    for beforehand in (True, False):
        g, lane, its, (da, db), mates, told, rnd = made(seed, seed < 40)
        c = g.choice(lane, *its)
        tables = {h: c.put(da, db, cross=h[0] != h[1], mate=mates[h]) for h in mates} if lane.legs == 2 else {(1, 1): c.put(da, db)}
        if beforehand:
            low = {h: t.least.copy() for h, t in tables.items()}
            for h, t in tables.items():
                M = c.whole(t)
                over.append(float((low[h] - M.min(2)).max()))
        got = []
        for turn in range(12):
            h = rnd.choice(sorted(tables))
            w = c.least(tables[h])
            got.append(w)
            if turn == 0 and not beforehand:
                rows.append(float(tables[h].known.mean()))
            if w is not None:
                e, by = rnd.randrange(2), rnd.choice((0.5, 1.0, 7.0))
                for t in tables.values():
                    c.dearer(t, e, (g.A, g.B)[e].row[w[1][e]], w[2 + e], by)
        said.append((got, told, [c.whole(t) for t in tables.values()]))
    whole += all(np.array_equal(a, b) for a, b in zip(said[0][2], said[1][2]))
    if repr(said[0][:2]) != repr(said[1][:2]):
        differ.append((seed, said[0][0][:2], said[1][0][:2]))
OS.Choice.ASKS = asks_
check('1. the least, what it takes and what was asked on the way: as with every row worked out beforehand, also after ends have become dearer', not differ, differ[:2])
check('2. the first time from a small part of the rows', np.mean(rows) < 0.25 and np.median(rows) < 0.2, (round(float(np.mean(rows)), 3), round(float(np.median(rows)), 3)))
check('3. what a row costs at the least is never said too high', max(over) <= 0.0, max(over))
check('4. the whole table asked for afterwards is the one worked out beforehand, with all that has been put on it', whole == 160, whole)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
