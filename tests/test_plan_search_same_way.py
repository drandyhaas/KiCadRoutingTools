#!/usr/bin/env python3
"""The crate's plan_search gives the way that a complete map of costs gives, to the cell.

  python3 tests/test_plan_search_same_way.py

A leg of the routes planned together is read off a map of what it costs to go to its targets (rust_router/src/tile_map.rs). The crate makes as much of
that map as it needs, tile by tile, from both ends, and stops; another engine may make all of it. The plan is the same with either only if the way is, so
every way is held against a map made whole here, by one heap and cell by cell, in the same whole-number prices, and read off by the same rule: on from
cell to cell as the costs say, by the first of eight steps that is as cheap as any other. On random grids of up to five layers:

1. walls, the net's own copper and other nets', prices by history and by other ways, vias barred and priced, a cheaper and a closed layer,
   several sources and pads, windows; sources on ground that is closed to the net; on open ground many ways cost the same, and the rule decides;
2. boxes wider than a tile, so that the way crosses tiles; and open ground with blocks of walls and of dear ground in it, vias nearly everywhere, where
   the most ways are as cheap as one another;
3. prices below one (the copper of a net's own other tap); and a supply pad's way down to its pour, any place round it, with one such via alone past all
   of them: worth going to, and no estimate may take the ground there for an empty board's;
4. a pad outside the window, a board open to its rim;
5. what is dear to the net handed over as tables -- the room of wide nets, the ground a net of a width of its own has no room on, two sizes of via;
6. from one end of a box to the other, some shut in at one of them: the legs the sources are asked for too; and one end deep in ground that costs a
   thousand steps a cell;
7. what a keep-out closes to the net handed over beside the tables, and the ground it pays for besides;
8. one leg after another on the same tables, changed a little in between: what is kept of their prices from leg to leg has to be made again where, and
   only where, they changed.

And no way may cost more than the cheapest in the plan's own prices, by more than these round.
"""
import heapq
import math
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
try:
    from grid_router import CellMask, CellTable, plan_search
except ImportError:
    print('SKIP: the crate has no CellTable')
    sys.exit(77)

SQ2, INF = math.sqrt(2.0), float('inf')
BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- {got}'))


def dear_ground(used, w, n, nl, nid, win, room, tight):
    """the cells dear to the net: in a wide net's room; and for a net of a width of its own near a wall, on ground another net's copper
    keeps, or within its reach of another's way or room in the window"""
    taken = room[0].reshape(nl, -1, w) > 0
    if tight is None:
        return taken.reshape(-1)
    near, theirs, r = tight
    out, k = (near | (theirs != 0) & (theirs != nid)).reshape(nl, -1, w).copy(), int(math.ceil(r))
    i0, j0, i1, j1 = win or (0, 0, w - 1, n // w - 1)
    for li, j, i in zip(*np.nonzero(taken | (used.reshape(nl, -1, w) > 0))):
        if i0 <= i <= i1 and j0 <= j <= j1:
            for y in range(max(0, j - k), min(n // w, j + k + 1)):
                for x in range(max(0, i - k), min(w, i + k + 1)):
                    out[li, y, x] |= (y - j) ** 2 + (x - i) ** 2 <= r * r + 1e-9
    return out.reshape(-1)


T, FAR, TOP = 32, 1 << 30, 200.0
STEPS = ((1, 1), (1, -1), (-1, 1), (-1, -1), (0, 1), (0, -1), (1, 0), (-1, 0))


def whole(x, most=1 << 25):
    """a price of `x` steps in whole numbers: 128 to a step, twelve figures of two kept"""
    p = np.clip(np.asarray(x, float) * 128.0 + 0.5, 1.0, most).astype(np.int64)
    over = np.maximum(np.floor(np.log2(p)).astype(np.int64) - 11, 0)
    return p >> over << over


slant = lambda p: p + (p * 53 + 64 >> 7)                                                                                   # noqa: E731
LONG = [0]              # (how many steps the last way by `plain` has)


def plain(own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, win=None, room=None, tight=None,
          small=None):
    """the way read off a whole map from the targets, the prices written into its tables first; and what it costs in the plan's own numbers, with the
    least a way can"""
    n, nl, pf = len(inz), len(lc), min(pf, TOP)
    hh = n // w
    if room is not None:
        dear = dear_ground(used, w, n, nl, nid, WIDER(win, w, hh), room, tight)
        hist = hist + room[1] * dear
        vhist = vhist + np.where(room[2] > 0, room[3], 0.0)
    via = (1.0 + vhist) * (1.0 + pf * vused)
    if small is not None:
        via = np.minimum(np.where((small[0] == 0) | (small[0] == nid), via, INF), (1.0 + vhist + small[2]) * (1.0 + pf * small[1]))
    i0, j0, i1, j1 = WIDER(win, w, hh)
    box = np.zeros((hh, w), bool)
    box[j0:j1 + 1, i0:i1 + 1] = True
    box = box.reshape(-1)
    layer = np.repeat(np.asarray(lc, float), n)
    step = layer / cmin * (1.0 + hist) * (1.0 + pf * used)
    fine = np.where(layer > 0, step, 1.0) * h * cmin, via * via_cost
    price, over = whole(np.where(layer > 0, step, 1.0)).tolist(), whole(via * via_cost / (h * cmin), 1 << 28).tolist()
    ground = (((own == 0) | (own == nid)) & np.tile(inz != 0, nl) & np.tile(box, nl) & (layer > 0)).tolist()
    spot = (((vown == 0) | (vown == nid)) & (inz != 0) & box).tolist()
    near = lambda u: [(u + dj * w + di, dj, di, u + di, u + dj * w) for dj, di in STEPS                                     # noqa: E731
                      if 0 <= u % n % w + di < w and 0 <= u % n // w + dj < hh]
    inside = lambda u: 0 <= u < n * nl and box[u % n] and lc[u // n] > 0                                                    # noqa: E731

    def made(price, over, slant):
        """the cost of every cell there is a way from, to the targets"""
        d, heap = {u: 0 for u in targets if inside(u)}, [(0, u) for u in targets if inside(u)]
        heapq.heapify(heap)
        while heap:
            c, u = heapq.heappop(heap)
            if c > d[u]:
                continue
            out = [(c + (slant(price[u]) if dj and di else price[u]), v) for v, dj, di, a, b in near(u)
                   if ground[v] and (not (dj and di) or ground[a] and ground[b])]
            if spot[u % n] and ground[u]:               # (a via ends on open ground)
                out += [(c + over[u % n], v) for v in range(u % n, n * nl, n) if v != u and ground[v]]
            for c_, v in out:
                if c_ < d.get(v, FAR):
                    d[v] = c_
                    heapq.heappush(heap, (c_, v))
        return d

    def ends(d, price, over, slant):
        """(what the way costs from a source, where it goes on from, the source): one on closed ground is left by a step or a via"""
        for u in sources:
            if not inside(u):
                continue
            if ground[u]:
                yield d.get(u, FAR), u, u
                continue
            for v, dj, di, a, b in near(u):
                if ground[v] and (not (dj and di) or ground[a] and ground[b]):
                    yield d.get(v, FAR) + (slant(price[v]) if dj and di else price[v]), v, u
            if spot[u % n]:
                for v in range(u % n, n * nl, n):
                    if v != u and ground[v]:
                        yield d.get(v, FAR) + over[u % n], v, u
    d = made(price, over, slant)
    it = min(ends(d, price, over, slant), key=lambda e: e[0], default=(FAR, 0, 0))
    LONG[0] = 0
    if it[0] >= FAR:
        return None, None
    fine = [a.tolist() for a in fine]
    least = min(e[0] for e in ends(made(*fine, lambda p: p * SQ2), *fine, lambda p: p * SQ2))
    u, way = it[1], [it[2]] if it[1] != it[2] else []
    way.append(u)
    while d[u] > 0:
        its = {(dj, di): v for v, dj, di, a, b in near(u) if v in d and d[u] == d[v] + (slant(price[v]) if dj and di else price[v])
               and (not (dj and di) or ground[a] and ground[b])}
        q = next((q for q in STEPS if q in its), None)
        u = its[q] if q else next(v for v in range(u % n, n * nl, n) if v != u and ground[v] and d.get(v, FAR) + over[u % n] == d[u])
        way.append(u)
    LONG[0] = len(way)
    cost = sum(fine[1][a % n] if (a - b) % n == 0 else fine[0][b] * (1.0 if abs(a - b) in (1, w) else SQ2) for a, b in zip(way, way[1:]))
    return way, cost / max(least, 1e-12)


def WIDER(win, w, hh):
    """a window in whole tiles of the board"""
    i0, j0, i1, j1 = win or (0, 0, w - 1, hh - 1)
    return i0 // T * T, j0 // T * T, min((i1 // T + 1) * T, w) - 1, min((j1 // T + 1) * T, hh) - 1


def laid(a, n, w):
    its = np.asarray(a, np.int32).reshape(-1, n // w, w)
    out = CellTable(len(its), n // w, w)
    for li, layer in enumerate(its):
        out.lay(li, layer)
    return out


def fast(own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, win=None, room=None, tight=None, small=None,
         shut=None, besides=None, table=None):
    """the crate's search of the same: its tables, each price a number of the one list of them. `table`: what makes them, where they are kept"""
    n = len(inz)
    table = table or (lambda a: laid(a, n, w))

    def mask(cells, layers):
        out = CellMask(layers, n // w, w)
        out.add(np.flatnonzero(cells))
        return out
    price, number = np.unique(np.concatenate(([0.0], hist, vhist)), return_inverse=True)
    price, number = np.concatenate(([0.0], price)), np.where(price[number] == 0.0, 0, number + 1)[1:]               # (number 0: no history)
    if tight is not None:
        near, theirs, r = tight
        tight = table(np.where(near, 1, 2 * (theirs != 0))), np.array([0, -1, 9], np.int32), r
    return plan_search(table(own), table(vown), table(used), table(vused), (table(number[:len(hist)]), table(number[len(hist):]), price), inz, lc, w, nid, h, cmin,
                       via_cost, pf, sources, np.array(targets, np.int32), win, shut=shut and (mask(shut[0], len(lc)), mask(shut[1], 1)),
                       besides=besides and (table(besides[0]), besides[1], table(besides[2]), besides[3]),
                       room=room and (table(room[0]), room[1], table(room[2]), room[3]), tight=tight,
                       small=small and (table(small[0]), table(small[1]), small[2]), least=min(0.0, hist.min(), vhist.min()))


def beside(rnd, c):
    """of a call, what a keep-out closes and the ground paid for besides: (the call with it in its tables, the call with it beside them)"""
    own, vown, used, vused, hist, vhist, *rest = c
    r = np.random.default_rng(rnd.randrange(1 << 30))
    near = lambda a, size: np.isin(np.arange(size), a)                                                                        # noqa: E731
    shut = [r.random(len(a)) < rnd.choice((0.0, 0.1, 0.3)) for a in (own, vown)]
    shut[0] &= ~near(rest[8], len(own))
    steps, by = r.choice(3, len(own), p=(0.8, 0.1, 0.1)), np.array([0.0, 0.25, 4.0])
    places, via = r.choice(2, len(vown), p=(0.7, 0.3)), np.array([0.0, 1.5])
    return ((np.where(shut[0], -1, own), np.where(shut[1], -1, vown), used, vused, hist + by[steps], vhist + via[places], *rest),
            (c, dict(shut=shut, besides=(steps, by, places, via))))


def case(rnd, wide=False, below=False, odd=None, dear=False, far=False, deep=False, blocks=False):
    """a random call; `wide`: a box of several tiles; `below`: some prices under one; `odd`: a pad outside the window, a board open to its rim;
    `dear`: with the tables of what is dear to the net, and of two sizes of via; `far`: from one end of the box to the other, some shut in;
    `deep`: the ground round one end others' and fought over long; `blocks`: walls and prices in blocks, the rest open"""
    w, hh, nl = (rnd.randint(70, 110), rnd.randint(40, 80), rnd.randint(1, 3)) if wide else (rnd.randint(8, 40), rnd.randint(8, 34), rnd.randint(1, 5))
    n, r = w * hh, np.random.default_rng(rnd.randrange(1 << 30))
    own = np.zeros(n * nl, np.int32)
    own[r.random(n * nl) < rnd.choice((0.0, 0.05, 0.25))] = -1
    own[r.random(n * nl) < 0.04] = 9
    vown = np.where(r.random(n) < rnd.choice((0.0, 0.5, 0.95)), -1, 0).astype(np.int32)
    some = lambda size, p, a: np.where(r.random(size) < p, a, 0)                                                              # noqa: E731
    p = rnd.choice((0.0, 0.1, 0.5))
    used, vused = some(n * nl, p, r.integers(1, 4, n * nl)).astype(np.int32), some(n, p, r.integers(1, 4, n)).astype(np.int32)
    hist = some(n * nl, p, r.choice([0.5, 1.0, 2.0, 0.1], n * nl)).astype(float)
    vhist = some(n, p, r.choice([0.5, 1.0, 7.25], n)).astype(float)
    if below:
        hist[r.random(n * nl) < 0.1] = -0.9
        vhist[r.random(n) < 0.1] = -0.9
    if blocks:
        own[:], used[:], hist[:], vown[:], vused[:] = 0, 0, 0.0, np.where(r.random(n) < 0.05, -1, 0), 0
        for a, its in [(own, (-1, 9))] * rnd.randint(2, 20) + [(hist, (0.1, 1.0, 4.0)), (used, (1, 2))] * rnd.randint(0, 10):
            j, i = rnd.randrange(hh), rnd.randrange(w)
            a.reshape(nl, hh, w)[rnd.randrange(nl), j:j + rnd.randint(1, 25), i:i + rnd.randint(1, 12)] = rnd.choice(its)
    inz = np.zeros((hh, w), np.uint8)
    inz[1:-1, 1:-1] = 1
    lc = [rnd.choice((1.0, 1.0, 1.5, 3.0)) for _ in range(nl)]
    if nl > 2 and rnd.random() < 0.3:
        lc[rnd.randrange(1, nl)] = -1.0
        own.reshape(nl, n)[[k for k in range(nl) if lc[k] <= 0]] = -1
    open_ = [k for k in range(nl) if lc[k] > 0]
    at = lambda a, b: (rnd.randint(a, b), rnd.randint(1, hh - 2))                                                             # noqa: E731
    begin = [at(1, 8 if far else w - 2) for _ in range(rnd.choice((1, 1, 3)))]
    src = [k * n + j * w + i for i, j in begin for k in rnd.sample(open_, rnd.randint(1, len(open_)))]
    pads = [at(w - 9 if far else 1, w - 2) for _ in range(rnd.choice((1, 1, 2, 4)))]
    if deep:
        for i, j in rnd.choice((begin, pads)):
            at_ = np.s_[max(j - 12, 0):j + 13, max(i - 12, 0):i + 13]
            for k in range(nl):
                its = hist.reshape(nl, hh, w)[k][at_]
                its[:], used.reshape(nl, hh, w)[k][at_] = r.integers(3, 40, its.shape), r.integers(1, 3, its.shape)
    elif far and rnd.random() < 0.3:              # (a wall on every layer round one end)
        for i, j in rnd.choice((begin, pads)):
            for k in range(6):
                own.reshape(nl, hh, w)[:, [max(j - 5, 0), min(j + 5, hh - 1)], max(i - k, 0):i + k + 1] = -1
                own.reshape(nl, hh, w)[:, max(j - k, 0):j + k + 1, [max(i - 5, 0), min(i + 5, w - 1)]] = -1
    a = rnd.choice((0, 0, 1, 2))
    spots = [(i + x, j + y) for i, j in pads for x in range(-a, a + 1) for y in range(-a, a + 1) if 1 <= i + x < w - 1 and 1 <= j + y < hh - 1]
    tgt = sorted({k * n + j * w + i for i, j in spots for k in rnd.sample(open_, rnd.randint(1, len(open_)))})
    win = None
    own[src] = 5 if rnd.random() < 0.7 else -1              # (a pad's cell may lie in another net's reach)
    if rnd.random() < 0.6 or odd == 'outside':
        i0, i1 = sorted(rnd.sample(range(1, w - 1), 2))
        j0, j1 = sorted(rnd.sample(range(1, hh - 1), 2))
        if odd != 'outside':
            held = tgt + src if far else tgt
            ti, tj = [t % n % w for t in held], [t % n // w for t in held]
            i0, i1, j0, j1 = min(i0, *ti), max(i1, *ti), min(j0, *tj), max(j1, *tj)
        win, seen = (i0, j0, i1, j1), inz.copy()
        if rnd.random() < 0.5:                  # (a window is kept to whether or not the board is closed outside it)
            inz[:] = 0
            inz[j0:j1 + 1, i0:i1 + 1] = seen[j0:j1 + 1, i0:i1 + 1]
    if odd == 'rim':
        inz[:], win = 1, None
        # (no way round the back of a row: the plain search numbers cells through, a board has a wall there)
        own.reshape(nl, hh, w)[:, :, 0] = -1
    return (own, vown, used, vused, hist, vhist, inz.reshape(-1), lc, w, 5, 0.1, min(lc[k] for k in open_), rnd.choice((0.2, 1.0, 7.5)),
            rnd.choice((0.0, 0.5, 2.0, 2.0e5) if not deep else (2.0e5,)), src, tgt, win, *(
                ((some(n * nl, 0.03, 1).astype(np.int32), 3.0, some(n, 0.1, 1).astype(np.int32), rnd.choice((0.7, 3.0))),
                 (r.random(n * nl) < 0.05, some(n * nl, 0.03, 9).astype(np.int32), rnd.choice((0.0, 1.0, 1.42, 2.5, 4.1))) if rnd.random() < 0.6 else None,
                 (np.where(r.random(n) < 0.5, -1, 0).astype(np.int32), some(n, p, 1).astype(np.int32), 1.0) if rnd.random() < 0.6 else None) if dear else ()))


def tap(rnd):
    """a supply pad's way: from one cell to any of the cells round it on another layer, a via dear, and one its net has already a way off"""
    w, nl, r_ = 131, rnd.randint(2, 4), rnd.randint(10, 20)
    n, r, c = w * w, np.random.default_rng(rnd.randrange(1 << 30)), w // 2
    own = np.where(r.random(n * nl) < rnd.choice((0.0, 0.05, 0.15)), -1, 0).astype(np.int32)
    vown = np.where(r.random(n) < rnd.choice((0.0, 0.3)), -1, 0).astype(np.int32)
    used, vused = np.zeros(n * nl, np.int32), np.zeros(n, np.int32)
    used[r.random(n * nl) < 0.05] = 5
    hist, vhist, inz = np.zeros(n * nl), np.zeros(n), np.zeros((w, w), np.uint8)
    inz[1:-1, 1:-1] = 1
    li, far = rnd.randrange(1, nl), r_ + rnd.randint(4, 14)
    i, j = rnd.choice(((c + far, c), (c, c - far), (c - far, c + far)))
    vhist[j * w + i], vown[j * w + i], own.reshape(nl, w, w)[:, j, i] = -0.9, 0, 0
    src, tgt = [c * w + c], [li * n + (c + y) * w + c + x for y in range(-r_, r_ + 1) for x in range(-r_, r_ + 1)]
    own[src] = 5
    return (own, vown, used, vused, hist, vhist, inz.reshape(-1), [1.0, *(rnd.choice((1.0, 2.5)) for _ in range(nl - 1))], w, 5, 0.05, 1.0, 7.5,
            0.857, src, [t for t in tgt if own[t] == 0], (1, 1, w - 2, w - 2))


rnd = random.Random(11)
for what, many, kw in (('1. random grids', 500, {}), ('2. boxes of several tiles', 50, dict(wide=True)),
                       ('2. open ground with blocks in it', 60, dict(wide=True, far=True, blocks=True)), ('3. prices below one', 200, dict(below=True)),
                       ('3. a pad\'s way to its pour, one cheap via past it', 20, None),
                       ('4. a pad outside the window', 60, dict(odd='outside')), ('4. a board open to its rim', 60, dict(odd='rim')),
                       ('5. dear ground and two sizes of via', 300, dict(dear=True)),
                       ('5. the same in boxes of several tiles', 30, dict(dear=True, wide=True)),
                       ('5. the same on a board open to its rim', 40, dict(dear=True, odd='rim')),
                       ('6. from one end to the other', 60, dict(wide=True, far=True)),
                       ('6. the same with dear ground', 40, dict(wide=True, far=True, dear=True)),
                       ('6. one end where every step costs a thousand', 40, dict(wide=True, far=True, deep=True)),
                       ('7. keep-outs and dearer ground beside the tables', 200, dict(dear=True, by=True)),
                       ('7. the same in boxes of several tiles', 30, dict(wide=True, by=True)),
                       ('7. the same on a board open to its rim', 40, dict(odd='rim', by=True))):
    ways, long, wrong, dearer = 0, 0, [], 0.0
    for k in range(many):
        c = tap(rnd) if kw is None else case(rnd, **{a: b for a, b in kw.items() if a != 'by'})
        c, (its, more) = beside(rnd, c) if kw and 'by' in kw else (c, (c, {}))
        (want, ratio), got = plain(*c), fast(*its, **more)
        ways, long, dearer = ways + (want is not None), long + (LONG[0] > 32), max(dearer, (ratio or 1.0) - 1.0)
        if got != want:
            wrong.append((k, want and len(want), got and len(got)))
    check(f'{what}: the same way in all {many} ({ways} have one, {long} of them longer than a tile; at the most {dearer * 100:.2f} % over the cheapest)',
          not wrong and ways > many / 6 and dearer < 0.03 and (long > many / 4 or what[0] != '6'), wrong[:5] or (ways, long, dearer))

# ---- 8. leg after leg on tables that change a little
wrong, n_, price = [], 0, np.array([0.0, 0.5, 1.0, 2.0, 7.25])
for k in range(12):
    r = np.random.default_rng(k)
    own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, src, tgt, win, *dear = case(rnd, wide=True, dear=k % 2 > 0)
    its = [own, vown, used, vused] + [r.integers(0, 5, len(a)) * (r.random(len(a)) < 0.1) for a in (hist, vhist)]
    room = dear[0] if dear else None
    its += list(room[::2]) if room else []
    tabs = [laid(a, len(inz), w) for a in its]
    for leg in range(12):
        for a, tab in zip(its, tabs):
            if rnd.random() < 0.5:
                # (a tenth of the board's cells, some of them side by side as a route's are)
                at = np.unique(np.concatenate((r.choice(len(a), len(a) // 20, replace=False), (r.choice(len(a) - 40, len(a) // 800 + 1)[:, None] + np.arange(40)).reshape(-1))))
                if tab in tabs[2:4] and rnd.random() < 0.5:
                    a[at] += 1
                    tab.add(at, 1)
                else:
                    a[at] = r.choice([0, 0, 0, 0, -1, 9], len(at)) if tab in tabs[:2] else r.integers(0, 2, len(at))
                    tab.put(at, a[at].astype(np.int64))
        pf = rnd.choice((pf, 2.0, 0.5))
        rest = inz, lc, w, nid, h, cmin, via_cost, pf, src
        want = plain(*its[:4], price[its[4]], price[its[5]], *rest, tgt, win, room and (its[6], room[1], its[7], room[3]))[0]
        got = plan_search(*tabs[:4], (*tabs[4:6], price), *rest, np.array(tgt, np.int32), win, room=room and (tabs[6], room[1], tabs[7], room[3]))
        n_ += 1
        if got != want:
            wrong.append((k, leg, want and len(want), got and len(got)))
check(f'8. leg after leg on tables that change in between: the same way in all {n_}', not wrong, wrong[:5])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
