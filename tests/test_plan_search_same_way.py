#!/usr/bin/env python3
"""The crate's plan_search finds the way the plain search finds, to the cell.

  python3 tests/test_plan_search_same_way.py

The search of the routes planned together runs in the crate with its tables laid out for speed: the ground read a tile at a time, the queue in
bands, neighbours and vias left out that cannot gain (rust_router/src/plan_search.rs). What comes back is the way itself, and of ways that
cost the same the plan keeps the one the plain search takes: another one is another board. So every way is held against the search as
written, one heap and nothing left out, on random grids of up to five layers:

1. walls, the net's own copper and other nets', prices by history and by other ways, vias barred and priced, a cheaper and a closed layer,
   several sources and pads, windows; on open ground many ways cost the same, and the order of the cells decides;
2. boxes wider than a tile, so that the way crosses tiles;
3. prices below one (the copper of a net's own other tap), where a cell is taken out again at a lower cost; and a supply pad's way down
   to its pour, any place round it, with one such via alone past all of them: worth going to, and no estimate may take the ground there
   for an empty board's before the search has come to it;
4. what the fast search leaves to the plain one: a pad outside the window, a board open to its rim, via offsets;
5. what is dear to the net handed over as tables -- the room of wide nets, the ground a net of a width of its own has no room on, two sizes
   of via -- against the same prices written into the tables beforehand;
6. from one end of a box to the other, some shut in at one of them: the searches that are asked from both ends first (the others are mostly
   found before that); and with one end deep in ground that costs millions a step, where the least of rounding is more than a millimetre;
7. what a keep-out closes to the net handed over beside the tables, and the ground it pays for besides, against the same written into them;
8. open ground with blocks of walls and of dear ground in it, and vias nearly everywhere: where steps are left out for another bend beside
   them, and where vias wait their turn.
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


ASKED = [0]             # (the cells the last search by `plain` took out)


def plain(own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, v_off, win=None, room=None,
          tight=None, small=None):
    """the search as written: (estimate, cost, cell) in one heap, the prices written into its tables first"""
    n, nl, tgt = len(inz), len(lc), set(targets)
    if win is not None:
        seen = np.zeros((n // w, w), bool)
        seen[win[1]:win[3] + 1, win[0]:win[2] + 1] = True
        inz = np.where(seen.reshape(-1), inz, 0)
    if room is not None:
        hist = hist + room[1] * dear_ground(used, w, n, nl, nid, win, room, tight)
        vhist = vhist + np.where(room[2] > 0, room[3], 0.0)
    if small is not None:
        run = np.where((small[0] == 0) | (small[0] == nid), (1.0 + vhist) * (1.0 + pf * vused), INF)
        vhist, vused = np.minimum(run, (1.0 + vhist + small[2]) * (1.0 + pf * small[1])) - 1.0, np.zeros_like(vused)
    own, vown, used, vused, hist, vhist, inz = (a.tolist() for a in (own, vown, used, vused, hist, vhist, inz))

    def left(idx):
        j, i = divmod(idx, w)
        d = min((max(abs(a - i), abs(b - j)) + (SQ2 - 1.0) * min(abs(a - i), abs(b - j)) for a, b in txy), default=1.0e9)
        return d * h * cmin

    moves = ((1, h, 0, 0), (-1, h, 0, 0), (w, h, 0, 0), (-w, h, 0, 0), (w + 1, h * SQ2, 1, w), (w - 1, h * SQ2, -1, w), (-w + 1, h * SQ2, 1, -w),
             (-w - 1, h * SQ2, -1, -w))
    g, par, heap, best, end = {}, {}, [], INF, None
    ASKED[0] = 0
    for u in sources:
        g[u] = 0.0
        heapq.heappush(heap, (left(u % n), 0.0, u))
    while heap:
        f, gu, u = heapq.heappop(heap)
        if f >= best:
            break
        if gu > g[u]:
            continue
        ASKED[0] += 1
        if u in tgt:
            best, end = gu, u
            continue
        li, idx = divmod(u, n)
        for d, sl, o1, o2 in moves:
            v, vi = u + d, idx + d
            if not 0 <= vi < n or own[v] not in (0, nid) and v not in tgt or not inz[vi]:
                continue
            if o1 and (not (0 <= idx + o1 < n and 0 <= idx + o2 < n) or own[u + o1] not in (0, nid) or own[u + o2] not in (0, nid)):
                continue
            gv = gu + sl * lc[li] * (1.0 + hist[v]) * (1.0 + pf * float(used[v]))
            if gv < g.get(v, INF):
                g[v], par[v] = gv, u
                heapq.heappush(heap, (gv + left(vi), gv, v))
        if vown[idx] in (0, nid):
            share = (sum(used[k * n + idx + o] for k in range(nl) for o in v_off if 0 <= k * n + idx + o < n * nl) + vused[idx]) if pf else 0
            gv = gu + via_cost * (1.0 + vhist[idx]) * (1.0 + pf * float(share))
            for k in range(nl):
                v = k * n + idx
                if k != li and lc[k] > 0 and gv < g.get(v, INF) and own[v] in (0, nid):
                    g[v], par[v] = gv, u
                    heapq.heappush(heap, (gv + left(idx), gv, v))
    if end is None:
        return None
    way = [end]
    while way[-1] in par:
        way.append(par[way[-1]])
    return way[::-1]


def fast(own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, v_off, win=None, room=None, tight=None,
         small=None, shut=None, besides=None):
    """the crate's search of the same: its tables, each price a number of the one list of them"""
    n = len(inz)

    def table(a):
        its = np.asarray(a, np.int32).reshape(-1, n // w, w)
        out = CellTable(len(its), n // w, w)
        for li, layer in enumerate(its):
            out.lay(li, layer)
        return out

    def mask(cells, layers):
        out = CellMask(layers, n // w, w)
        out.add(np.flatnonzero(cells))
        return out
    price, number = np.unique(np.concatenate((hist, vhist)), return_inverse=True)
    if tight is not None:
        near, theirs, r = tight
        tight = table(np.where(near, 1, 2 * (theirs != 0))), np.array([0, -1, 9], np.int32), r
    return plan_search(table(own), table(vown), table(used), table(vused), (table(number[:len(hist)]), table(number[len(hist):]), price), inz, lc, w, nid, h, cmin,
                       via_cost, pf, sources, np.array(targets, np.int32), txy, v_off, win, shut=shut and (mask(shut[0], len(lc)), mask(shut[1], 1)),
                       besides=besides and (table(besides[0]), besides[1], table(besides[2]), besides[3]),
                       room=room and (table(room[0]), room[1], table(room[2]), room[3]), tight=tight,
                       small=small and (table(small[0]), table(small[1]), small[2]), least=min(0.0, hist.min(), vhist.min()))


def beside(rnd, c):
    """of a call, what a keep-out closes and the ground paid for besides: (the call with it in its tables, the call with it beside them)"""
    own, vown, used, vused, hist, vhist, *rest = c
    r = np.random.default_rng(rnd.randrange(1 << 30))
    near = lambda a, size: np.isin(np.arange(size), a)                                                                        # noqa: E731
    shut = [r.random(len(a)) < rnd.choice((0.0, 0.1, 0.3)) for a in (own, vown)]
    shut[0] &= ~near(rest[8] + rest[9], len(own))
    steps, by = r.choice(3, len(own), p=(0.8, 0.1, 0.1)), np.array([0.0, 0.25, 4.0])
    places, via = r.choice(2, len(vown), p=(0.7, 0.3)), np.array([0.0, 1.5])
    return ((np.where(shut[0], -1, own), np.where(shut[1], -1, vown), used, vused, hist + by[steps], vhist + via[places], *rest),
            (c, dict(shut=shut, besides=(steps, by, places, via))))


def case(rnd, wide=False, below=False, odd=None, dear=False, far=False, deep=False, blocks=False):
    """a random call; `wide`: a box of several tiles; `below`: some prices under one; `odd`: what the fast search does not take on;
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
                its[:], used.reshape(nl, hh, w)[k][at_] = r.integers(50, 700, its.shape) / rnd.choice((1.0, 3.0)), r.integers(1, 3, its.shape)
    elif far and rnd.random() < 0.3:              # (a wall on every layer round one end)
        for i, j in rnd.choice((begin, pads)):
            for k in range(6):
                own.reshape(nl, hh, w)[:, [max(j - 5, 0), min(j + 5, hh - 1)], max(i - k, 0):i + k + 1] = -1
                own.reshape(nl, hh, w)[:, max(j - k, 0):j + k + 1, [max(i - 5, 0), min(i + 5, w - 1)]] = -1
    a = rnd.choice((0, 0, 1, 2))
    spots = [(i + x, j + y) for i, j in pads for x in range(-a, a + 1) for y in range(-a, a + 1) if 1 <= i + x < w - 1 and 1 <= j + y < hh - 1]
    tgt = sorted({k * n + j * w + i for i, j in spots for k in rnd.sample(open_, rnd.randint(1, len(open_)))})
    txy, win = rnd.choice((spots, pads)), None
    own[src] = 5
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
            rnd.choice((0.0, 0.5, 2.0, 2.0e5) if not deep else (2.0e5,)), src, tgt, txy, [1, -1, w, -w] if odd == 'offsets' else [], win, *(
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
            0.857, src, [t for t in tgt if own[t] == 0], [(c, c)], [], (1, 1, w - 2, w - 2))


rnd = random.Random(11)
for what, many, kw in (('1. random grids', 700, {}), ('2. boxes of several tiles', 60, dict(wide=True)), ('3. prices below one', 250, dict(below=True)),
                       ('3. a pad\'s way to its pour, one cheap via past it', 60, None),
                       ('4. a pad outside the window', 60, dict(odd='outside')), ('4. a board open to its rim', 60, dict(odd='rim')),
                       ('4. via offsets', 60, dict(odd='offsets')), ('5. dear ground and two sizes of via', 400, dict(dear=True)),
                       ('5. the same in boxes of several tiles', 40, dict(dear=True, wide=True)),
                       ('5. the same on a board open to its rim', 40, dict(dear=True, odd='rim')),
                       ('6. from one end to the other', 80, dict(wide=True, far=True)),
                       ('6. the same with dear ground', 50, dict(wide=True, far=True, dear=True)),
                       ('6. one end where every step costs millions', 60, dict(wide=True, far=True, deep=True)),
                       ('7. keep-outs and dearer ground beside the tables', 300, dict(dear=True, by=True)),
                       ('7. the same in boxes of several tiles', 40, dict(wide=True, by=True)),
                       ('7. the same on a board open to its rim', 40, dict(odd='rim', by=True)),
                       ('8. open ground with blocks in it', 100, dict(wide=True, far=True, blocks=True))):
    ways, long, wrong = 0, 0, []
    for k in range(many):
        c = tap(rnd) if kw is None else case(rnd, **{a: b for a, b in kw.items() if a != 'by'})
        c, (its, more) = beside(rnd, c) if kw and 'by' in kw else (c, (c, {}))
        want, got = plain(*c), fast(*its, **more)
        ways, long = ways + (want is not None), long + (ASKED[0] > 256)
        if got != want:
            wrong.append((k, want and len(want), got and len(got)))
    check(f'{what}: the same way in all {many} ({ways} have one, {long} are not found soon)',
          not wrong and ways > many / 6 and (long > many / 2 or what[0] not in '68'), wrong[:5] or (ways, long))

# a cost so small that a 32-bit number holds it badly, and one via to cross by: what it costs to leave there is not rounded down
inz = np.zeros((18, 19), np.uint8)
inz[1:-1, 1:-1] = 1
none, shut = np.zeros(2 * 342, np.int32), np.full(342, -1, np.int32)
shut[21] = 0
c = (none, shut, none, none[:342], np.zeros(2 * 342), np.zeros(342), inz.reshape(-1), [1.0, 1.0], 19, 5, 1e-40, 1.0, 1e-38, 0.0, [20], [663], [(17, 16)], [], None)
check('8. the only via, at a cost of next to nothing', fast(*c) == plain(*c) is not None and ASKED[0] > 256, ASKED[0])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
