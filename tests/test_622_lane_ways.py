#!/usr/bin/env python3
"""The way a lane has between two parts on a layer, past what stands there (awx/lane_ways.py).

  python3 tests/test_622_lane_ways.py

1. nothing between the parts: every way is the straight one;
2. a bar of copper across the straight way on one layer: longer there by the way round its end, straight on the other layers -- and as
   long as the shortest way over a fine grid of the places Beside allows, within a hundredth;
3. the bar from wall to wall: no way on that layer;
4. two bars with a gap a lane's middle fits in: through the gap; one it does not fit in by a hair: round;
5. no point of any way drawn stands nearer anything than a lane may (Beside.spare);
6. a third part's lattice on the way: straight through where it leaves the layer open, and round it on its pads' layer; `round` goes round it
   on every layer, a lane's bar off;
7. an area closed to lanes (an island the lanes' route goes round as one box) is gone round though no copper stands in it;
8. what a way passes is counted along the way it takes, not along the straight;
9. a passage between two things that stand is found once, with the lanes that fit there, and a way that leads through it known; a wide one
   is none;
10. a way goes round the lattices of its own two parts, and comes to an end from outside its face; where the two lattices lie over each other, across
   a short gap, on the sides that face each other round the pads alone;
11. the same asked from a place of no part to others;
12. a way that goes round a thing stands also in the thing's passage on whose side its straight line passes the middle;
13. the gap between two parts is a passage at every pitch along it, where it does not hold all that is laid;
14. a sight line is asked once, and what several processes read of one board is worked out by whoever comes to it first.
15. where two things stand nearest each other is found without a table of all their points with all: the same two points to the digit, on tracks side by
   side the first of the many that are as near;
16. which of all the ways cross a line laid across them, asked of all at once: as each answers by itself, on every layer, past a third part and round it -- and with a step
   inside its part at either end, of a line that runs along the very edge the ways begin at;
17. the ways among many corners are found with no table of all of them by all, and what is found is nobody's to write to;
18. which of many straights cross which of many segments, those of lines, is the answer to each pair asked by itself: ends that touch, one on another, a segment of no length;
19. TWO LINES CROSS WHERE THEY CHANGE SIDES: at a corner both turn at, along an edge both run on, they do or only touch, and the answer is the same whichever of the two is
   asked about the other and whichever way round each runs; two that go over each other and come back do;
20. the points of several lists of them, each once and in their order;
21. a sight line walked by leaps where all about it is open: nothing is on the way of a leap that a walk step by step would have come to, and every line between two corners is told as by such a walk.
"""
import heapq
import itertools
import os
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import lane_ways as LW  # noqa: E402
import round_room  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']


def board(tracks=(), closed=(), vias=()):
    seg = [types.SimpleNamespace(start_x=a, start_y=b, end_x=c, end_y=d, width=w, layer=L, net_id=99) for a, b, c, d, w, L in tracks]
    info = types.SimpleNamespace(board_outline=[(-20, -20), (40, -20), (40, 40), (-20, 40)], board_bounds=(-20, -20, 40, 40), board_cutouts=[])
    pcb = types.SimpleNamespace(footprints={}, vias=[types.SimpleNamespace(x=x, y=y, size=d, net_id=99) for x, y, d in vias], segments=seg, board_info=info, zones=[], keepouts=[], nets={})
    return round_room.Beside(pcb, LAYERS, 0.1, 0.1, 0.02, 0.23, edge=0.2, closed=closed)


# the source below (its edge along y = 4), the part above (y = 10), 6 mm between; a third part to the side
BOX = {'A': (0.0, 0.0, 10.0, 4.0), 'B': (0.0, 10.0, 10.0, 14.0)}
P, Q = [(2.0, 4.0), (5.0, 4.0), (9.0, 4.0)], [(1.0, 10.0), (5.0, 10.0), (8.0, 10.0)]
straight = np.array([[np.hypot(p[0] - q[0], p[1] - q[1]) for q in Q] for p in P])


def ways(B, box=BOX, own=None, marks=()):
    W = LW.Ways(B, box, box, own or {r: () for r in box})
    return W, W.between('A', P, 'B', Q, marks)


W, w = ways(board())
check('1. nothing between: the straight ways', all(np.allclose(w.length(L), straight) for L in LAYERS), w.length('F.Cu'))

wall = [(3.0, 7.0, 7.0, 7.0, 0.2, 'F.Cu')]
B = board(wall)
W, w = ways(B)
got = w.length('F.Cu')


def grid(B, k, p, h=0.05):
    """the shortest way over a fine grid (steps to the 16 nearest), its middle where Beside allows"""
    xs, ys = np.arange(-2.0, 12.0 + h / 2, h), np.arange(4.0, 10.0 + h / 2, h)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    ok = (B.spare(np.stack([X.ravel(), Y.ravel()], 1))[0][:, k] >= 0).reshape(X.shape)
    D = np.full(X.shape, np.inf)
    s = int(round((p[0] - xs[0]) / h)), 0
    D[s] = 0.0
    todo = [(0.0, s)]
    moves = [(a, b) for a in range(-3, 4) for b in range(-3, 4) if np.gcd(a, b) == 1]
    while todo:
        d, (i, j) = heapq.heappop(todo)
        if d > D[i, j]:
            continue
        for a, b in moves:
            u, v = i + a, j + b
            if 0 <= u < len(xs) and 0 <= v < len(ys) and ok[u, v]:
                x = d + h * np.hypot(a, b)
                if x < D[u, v] - 1e-12:
                    D[u, v] = x
                    heapq.heappush(todo, (x, (u, v)))
    return [D[int(round((q[0] - xs[0]) / h)), -1] for q in Q]


ref = np.array([grid(B, 0, p) for p in P])
check('2. round the end of what stands across, straight on the others', got[1, 1] > straight[1, 1] + 0.5 and np.allclose(w.length('B.Cu'), straight), got)
check('2. ...and as long as the shortest way there is', (np.abs(got - ref) < 0.03 * ref).all() and (got >= straight - 1e-9).all(), (got, ref))

W3, w3 = ways(board([(-20.0, 7.0, 40.0, 7.0, 0.2, 'F.Cu')]))
check('3. from wall to wall: none', (w3.length('F.Cu') >= LW.NONE).all() and w3.points('F.Cu', 1, 1) is None and np.allclose(w3.length('In1.Cu'), straight))

# (a lane's middle keeps 0.05 + 0.1 + 0.01 off copper; the bars' own half width 0.1: the gap between their ends' centres)
need = 2 * (0.1 + 0.16)
for more, through in ((0.05, True), (-0.01, False)):
    g = (need + more) / 2
    Wg, wg = ways(board([(1.0, 7.0, 5.0 - g, 7.0, 0.2, 'F.Cu'), (5.0 + g, 7.0, 9.0, 7.0, 0.2, 'F.Cu')]))
    check(f'4. a gap {more:+.2f} mm to a lane\'s bar: ' + ('through it' if through else 'round'), (wg.length('F.Cu')[1, 1] < 6.01) == through, wg.length('F.Cu')[1, 1])

low = min(float(b.spare(v.drawn('F.Cu', i, j))[0][1:-1, 0].min()) for b, v in ((B, w),) for i in range(3) for j in range(3))
check('5. no way drawn stands nearer anything than a lane may', low > -0.002, low)

box = dict(BOX, C=(4.0, 6.0, 6.0, 8.0))
Wc, wc = ways(board(), box, {'A': (), 'B': (), 'C': ('F.Cu',)})
bar = Wc.beside.bar
check('6. through a third part where it is open, round it where its pads stand', abs(wc.length('In1.Cu')[1, 1] - 6.0) < 1e-9 and wc.length('F.Cu')[1, 1] > 6.3, (wc.length('In1.Cu')[1, 1], wc.length('F.Cu')[1, 1]))
far = wc.length('In1.Cu', True)
pts = wc.drawn('In1.Cu', 1, 1, True)
off = np.maximum(np.maximum(4.0 - pts[:, 0], pts[:, 0] - 6.0), np.maximum(6.0 - pts[:, 1], pts[:, 1] - 8.0)).min()
check('6. ...and round it on every layer when asked, a lane\'s bar off', far[1, 1] > 6.3 and off >= bar - 1e-6, (far[1, 1], off, bar))

Wi, wi = ways(board(closed=[([(3.0, 6.5), (7.0, 6.5), (7.0, 7.5), (3.0, 7.5)], 'island', ['B.Cu'])]))
check('7. round an island as one box, on its layer', wi.length('B.Cu')[1, 1] > 6.5 and abs(wi.length('F.Cu')[1, 1] - 6.0) < 1e-9, (wi.length('B.Cu')[1, 1], wi.length('F.Cu')[1, 1]))

W8, w8 = ways(B, marks=[((4.5, 6.5, 5.5, 7.5), {'F.Cu', 'B.Cu'}), ((2.0, 6.5, 2.95, 7.5), {'F.Cu'}), ((7.05, 6.5, 8.0, 7.5), {'F.Cu'})])
check('8. what a way passes is what stands along it', w8.passes('F.Cu')[1, 1] == 1 and w8.passes('B.Cu')[1, 1] == 1 and w8.passes('In1.Cu')[1, 1] == 0, [int(w8.passes(L)[1, 1]) for L in LAYERS])

# (two bars end 0.7 mm apart: 0.7 - 2 x 0.16 = 0.38 mm for the lanes' middles at 0.23 a lane: two lanes)
for apart, want in ((0.7, 2), (0.4, 1), (2.5, None)):
    g = apart / 2 + 0.1
    Wp, wp = ways(board([(1.0, 7.0, 5.0 - g, 7.0, 0.2, 'F.Cu'), (5.0 + g, 7.0, 9.0, 7.0, 0.2, 'F.Cu')]))
    S, fit = Wp.passages(0)[:2]
    at = wp.crosses('F.Cu', wp.points('F.Cu', 1, 1))
    if want is None:
        check('9. a wide gap is no passage', len(fit) == 0 and not at, fit)
        continue
    check(f'9. {apart} mm between two bars: {want} lane(s) fit; the way through it is known to be, the way round its end not', list(fit) == [want] and at == {0} and int(Wp.passages(0)[3][0] + 1e-6) == want
          and not wp.crosses('F.Cu', np.array([(5.0, 4.0), (0.5, 6.0), (0.5, 8.0), (5.0, 10.0)])), (list(fit), at))

# (the parts' lattices 0.4 mm over each other, their pads apart: the ends that face each other)
lat, pads = {'A': (0.0, 0.0, 10.0, 7.2), 'B': (0.0, 6.8, 10.0, 14.0)}, {'A': (1.0, 1.0, 9.0, 6.2), 'B': (1.0, 7.8, 9.0, 13.0)}
Wo = LW.Ways(board(), lat, pads, {'A': (), 'B': ()})
wo = Wo.between('A', [(2.0, 7.2), (5.0, 7.2)], 'B', [(5.0, 6.8), (8.0, 14.0)])
got = wo.length('F.Cu')
check('10. ends that face each other across lattices that lie over each other have their straight way; one behind goes round the pads', abs(got[1, 0] - 0.4) < 1e-9
      and got[1, 1] < LW.NONE and got[1, 1] > np.hypot(3.0, 6.8) + 0.5, got)

# (an end on B's side face, the lanes coming up from below past that side: the way in through B's own lattice, between its edge and its pads, is none)
lat, pads = {'A': (0.0, 0.0, 10.0, 3.0), 'B': (0.0, 6.0, 8.0, 14.0)}, {'A': (1.0, 1.0, 9.0, 2.0), 'B': (1.0, 8.5, 6.0, 13.0)}
Ws = LW.Ways(board(), lat, pads, {'A': (), 'B': ()})
ws = Ws.between('A', [(2.0, 3.0)], 'B', [(8.0, 12.0), (2.0, 6.0)])
p = ws.points('F.Cu', 0, 0)
q = np.concatenate([a + (b - a) * np.linspace(0, 1, 50)[:, None] for a, b in zip(p, p[1:])])
check('10. an end on a side face is come to from outside it, round the corner of the lattice, not through the part', not ((q[:, 0] < 8.0 - 1e-3) & (q[:, 1] > 6.0 + 1e-3)).any()
      and abs(ws.length('F.Cu')[0, 0] - (np.hypot(6.0, 3.0) + 6.0)) < 0.02 and abs(ws.length('F.Cu')[0, 1] - 3.0) < 1e-9, (p.tolist(), ws.length('F.Cu')))

# (from a place to places of no part, in a box round them)
Wn = LW.Ways(B, {'here': (2.0, 5.0, 8.0, 9.0)}, {'here': (2.0, 5.0, 8.0, 9.0)}, {'here': ()})
wn = Wn.between(None, [(5.0, 6.0)], None, [(5.0, 8.0), (2.0, 8.0)])
check('11. from a place of no part to others, past what stands', 3.5 < wn.length('F.Cu')[0, 0] < 6.0 and abs(wn.length('B.Cu')[0, 0] - 2.0) < 1e-9, (wn.length('F.Cu'), wn.length('B.Cu')))

# (a via right on the straight line from (5, 4) to (5, 10), one more on either side of it: two passages)
for off in (0.004, -0.004, 0.3):
    Wv, wv = ways(board(vias=[(5.0 + off, 7.0, 0.4), (4.0 + off, 7.0, 0.4), (6.0 + off, 7.0, 0.4)]))
    S, fit = Wv.passages(0)[:2]
    mids = (S[:, 0] + S[:, 2]) / 2
    pts = wv.points('F.Cu', 1, 1)
    own = {g for g in range(len(S)) if LW.across(pts[:-1], pts[1:], S[g:g + 1]).any()}
    line = {g for g in range(len(S)) if (mids[g] < 5.0 + off) == (off > 0)}
    at = wv.crosses('F.Cu', pts)
    check(f'12. a via {off:+.3f} mm beside the straight line: in the passage the way goes through and in the one on the line\'s side', len(S) == 2 and at == own | line and len(own) == 1, (at, own, line))

# (the gap between the two parts, 6 mm: with 24 lanes in all it is no passage, with more it is one at every pitch along it, a pitch off either part)
def gap(lanes, tracks=()):
    b = board(tracks)
    W_ = LW.Ways(b, BOX, BOX, {'A': (), 'B': ()}, shut=('A',), lanes=lanes)
    return b, W_, W_.between('A', [(2.0, 4.0), (8.0, 4.0)], 'B', [(8.0, 10.0), (8.5, 10.0)])


b, Wg, wg = gap(24.0)
check('13. a gap between two parts that holds every lane is no passage', not len(Wg.passages(0)[1]))
b, Wg, wg = gap(40.0)
S, _f, _t, wide = Wg.passages(0)
want = (6.0 - 2 * b.pitch) / b.pitch + 1.0
across = [len(wg.crosses('F.Cu', wg.points('F.Cu', p, q))) for p, q in ((0, 0), (1, 0), (1, 1))]
check('13. ...one that does not is one at every pitch along it: a lane straight across is in none, one that runs along the gap in each it passes', np.allclose(wide, want)
      and np.allclose(S[:, 1], 4.0) and np.allclose(S[:, 3], 10.0) and np.allclose(np.diff(np.sort(S[:, 0])), b.pitch) and across[1] == 0 and abs(across[0] - 6.0 / b.pitch) <= 1
      and abs(across[2] - 0.5 / b.pitch) <= 1, (wide[:2], want, across))
b, Wg, wg = gap(40.0, [(1.0, 7.0, 5.0, 7.0, 0.2, 'F.Cu')])
S1 = Wg.passages(0)[0]
check('13. ...where nothing else stands in it', len(S1) < len(S) and not ((S1[:, 0] > 1.0) & (S1[:, 0] < 5.0)).any() and len(Wg.passages(1)[0]) == len(S), (len(S), len(S1)))

# (what is read of a board kept for the processes that read the same: each begins at another part of it)
W0, _w = ways(board(wall))
U, V = np.random.default_rng(1).uniform([0.0, 4.0], [10.0, 10.0], (2, 150, 2))
every = np.ones((150, 150), bool)
plain = W0.clear(U, V, 0, every)
half = np.random.default_rng(2).uniform(size=every.shape) < 0.5
check('14. of the lines asked for alone, and the rest after them: the same as all at once', not (W0.clear(U, V, 0, half) & ~half).any()
      and np.array_equal(W0.clear(U, V, 0, half) | W0.clear(U, V, 0, ~half), plain) and 0 < plain.mean() < 1, plain.mean())
walked, real = [0], LW.Ways.march
LW.Ways.march = lambda self, a, d, k: (walked.__setitem__(0, walked[0] + len(a)), real(self, a, d, k))[1]
W0.seen(U, V, 0, half)
W0.seen(U, V, 0, every)
check('14. a line is asked once, whoever asks', walked[0] == every.size and np.array_equal(W0.seen(U, V, 0, half) & half, plain & half) and walked[0] == every.size, walked)
with tempfile.TemporaryDirectory() as folder:
    same, done = [], []
    LW.Ways.LINES = 1000
    for turn in (0, 1, 2, 3, 0):
        walked[0], LW.KEPT[:] = 0, (folder, turn, 4)
        Wk, wk = ways(board(wall))
        same.append(np.array_equal(Wk.F, W0.F) and np.array_equal(Wk.clear(U, V, 0, every), plain) and np.array_equal(wk.length('F.Cu'), _w.length('F.Cu')))
        done.append(walked[0])
    names = len(os.listdir(folder))
    Wm, wm = ways(board([(3.0, 7.0, 7.0, 7.1, 0.2, 'F.Cu')]))
    check('14. kept, every process reads the same, those after the first nothing over again', all(same) and done[0] >= every.size and not any(done[1:]), (same, done))
    check('14. ...and of another board nothing', len(os.listdir(folder)) > names and not np.array_equal(Wm.F, W0.F))
    # (a process that comes to it while another is at its first piece: it begins elsewhere, and does what is not there)
    order = []

    def work(i):
        order.append(i)
        return np.array([i])
    LW.KEPT[:] = folder, 2, 4
    got = LW.pieces(b'x', 8, work)
    os.remove(next(os.path.join(folder, f) for f in os.listdir(folder) if f.endswith('.5.npy') and np.load(os.path.join(folder, f)).tolist() == [5]))
    LW.KEPT[:] = folder, 1, 4
    again = LW.pieces(b'x', 8, work)
    check('14. each begins at its own part and goes once round, and does what is missing alone', order == [4, 5, 6, 7, 0, 1, 2, 3, 5] and [int(v[0]) for v in got] == [int(v[0]) for v in again] == list(range(8)), order)
    LW.forget()
    check('14. ...and when the ends are found the folder goes', not os.path.exists(folder) and LW.KEPT == [None, 0, 1])
    os.makedirs(folder)
LW.Ways.march = real

# ---- 15
ring = np.stack([np.cos(np.arange(24) * np.pi / 12), np.sin(np.arange(24) * np.pi / 12)], 1)


def outline(x0, y0, x1, y1, h=0.05):
    n = int(np.ceil(np.hypot(x1 - x0, y1 - y0) / 0.1 - 1e-9))
    return np.concatenate([np.array((x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n)) + h * ring for i in range(n + 1)])


def table(P, Q):
    d = np.hypot(P[:, None, 0] - Q[None, :, 0], P[:, None, 1] - Q[None, :, 1])
    a, b = divmod(int(d.argmin()), d.shape[1])
    return float(d[a, b]), a, b


rng = np.random.default_rng(1)
two = {'side by side': (outline(0, 0, 9, 0), outline(0.3, 0.3, 7, 0.3)), 'on the slant': (outline(0, 0, 6, 6), outline(0.4, 0, 6.4, 6)), 'apart in one place': (outline(0, 0, 9, 0), outline(2, 0.7, 9, 3)),
       'short': (outline(0, 0, 0.3, 0), outline(0, 0.4, 0.2, 0.9)), 'clouds': (rng.uniform(0, 3, (900, 2)), rng.uniform(0, 3, (900, 2)) + (3.2, 0))}
got = {k: (LW.nearest(*v, 2.0), table(*v)) for k, v in two.items()}
check('15. the nearest two points as a table of them all has them, to the digit', all(a == b for a, b in got.values()), got)
check('15. ...none where the two stand farther apart than was asked', LW.nearest(outline(0, 0, 9, 0), outline(0, 2.2, 9, 2.2), 2.0)[0] == np.inf)
import tracemalloc  # noqa: E402
tracemalloc.start()
far = LW.nearest(outline(0, 0, 40, 0), outline(0, 0.3, 60, 0.3), 2.0)
held = tracemalloc.get_traced_memory()[1] / 1e6
tracemalloc.stop()
check('15. ...and two long lanes side by side take no table of theirs (1100 megabytes)', abs(far[0] - 0.2) < 1e-9 and held < 60, (far, held))

# ---- 16
rnd = np.random.default_rng(16)
Bm = board([(x, y, x + dx, y + dy, 0.2, 'F.Cu') for x, y, dx, dy in np.column_stack([rnd.uniform(0, 10, 14), rnd.uniform(4.8, 9.2, 14), rnd.uniform(-1.5, 1.5, 14), rnd.uniform(-0.6, 0.6, 14)]).tolist()])
Wm = LW.Ways(Bm, {**BOX, 'C': (4.0, 6.0, 7.0, 8.0)}, {**BOX, 'C': (4.0, 6.0, 7.0, 8.0)}, {'A': (), 'B': (), 'C': ('B.Cu',)})
wm = Wm.between('A', [(x, 4.0) for x in np.linspace(0.5, 9.5, 13)], 'B', [(x, 10.0) for x in np.linspace(0.5, 9.5, 11)])
crossed = lambda got: np.zeros((13, 11), bool) if got is None else got             # noqa: E731
bad, seen, bent = [], 0, 0
for L in LAYERS:
    for round_ in (False, True):
        for lines in (rnd.uniform((0, 4, 0, 4), (10, 10, 10, 10), (3, 4)) for _ in range(6)):
            got = crossed(wm.cross(L, lines, round_))
            for p in range(13):
                for q in range(11):
                    pts = wm.points(L, p, q, round_)
                    want = pts is not None and bool(LW.across(pts[:-1], pts[1:], lines).any())
                    seen, bent = seen + want, bent + (pts is not None and len(pts) > 2)
                    if bool(got[p, q]) != want:
                        bad.append((L, round_, p, q))
check('16. which ways cross a line, asked of all at once: as each by itself', not bad and seen > 100 and bent > 100, (bad[:4], seen, bent))
check('16. ...no line, no way', wm.cross('F.Cu', np.zeros((0, 4))) is None)
bad, seen, off = [], [0, 0], lambda at, a, b: float(np.hypot(*(at - a - np.clip(np.dot(at - a, b - a) / max(np.dot(b - a, b - a), 1e-18), 0.0, 1.0) * (b - a))))
for L in LAYERS:
    for round_ in (False, True):
        for n in range(6):
            lines, at, r = rnd.uniform((0, 4, 0, 4), (10, 10, 10, 10), (n + 1, 4)), rnd.uniform((0, 4), (10, 10), (n + 1, 2)), rnd.uniform(0.1, 0.6, n + 1)
            hits = [np.zeros((13, 11), bool) if v is None else v for v in (wm.meets(L, LW.lies_across(lines), round_), wm.meets(L, LW.runs_beside(at, r), round_))]
            for p in range(13):
                for q in range(11):
                    pts = wm.points(L, p, q, round_)
                    want = [False, False] if pts is None else [bool(LW.across(pts[:-1], pts[1:], lines).any()), any(off(o, a, b) < r_ for o, r_ in zip(at, r) for a, b in zip(pts, pts[1:]))]
                    seen = [i + j for i, j in zip(seen, want)]
                    if [bool(v[p, q]) for v in hits] != want:
                        bad.append((L, round_, p, q, want))
check('16. ...and which ways a track lies across, and which pass a via nearer than they may', not bad and min(seen) > 100, (bad[:4], seen))
check('16. ...none where none does', wm.meets('F.Cu', LW.lies_across(np.array([[20.0, 20.0, 21.0, 20.0]]))) is None)
PA, QA = [(x, 4.0) for x in np.linspace(0.5, 9.5, 13)], [(x, 10.0) for x in np.linspace(0.5, 9.5, 11)]
wm = Wm.between('A', PA, 'B', QA, inside=([(x, y - 0.4) for x, y in PA], [(x, y + 0.4) for x, y in QA]))
bad, seen = [], []
for line in ([(3.0, 3.6), (3.0, 4.0), (8.0, 4.0), (8.0, 3.6)], [(-1.0, 7.0), (-1.0, 4.0), (6.2, 4.0), (6.2, 3.6)], [(2.0, 10.4), (2.0, 10.0), (7.0, 10.0), (9.9, 7.0)], [(2.3, 3.6), (2.3, 4.0), (6.0, 10.0), (6.0, 10.4)]):
    for line in (np.array(line, float), np.array(line[::-1], float)):
        for L in LAYERS:
            got = crossed(wm.cross(L, np.concatenate([line[:-1], line[1:]], 1)))
            want = np.array([[pts is not None and LW.change_sides(np.concatenate([wm.inside[0][p:p + 1], pts, wm.inside[1][q:q + 1]]), line, True) for q in range(11) for pts in (wm.points(L, p, q),)] for p in range(13)])
            seen.append((int(want.sum()), int(got.sum())))
            bad += [(L, line.tolist())] if (got != want).any() else []
check('16. ...with a step inside its part at either end: a line that runs along the edge the ways begin or end at goes over those that go in between its ends, whichever way round it runs',
      not bad and all(a == b and a for a, b in seen) and all(seen[i:i + 3] == seen[i + 3:i + 6] for i in range(0, len(seen), 6)), (bad[:2], seen))

# ---- 17
some = [(float(x), float(y), float(x) + 0.3, float(y), 0.2, 'F.Cu') for x in np.arange(-2.4, 12.4, 0.8) for y in np.arange(4.4, 9.8, 0.75)]
ways(board(some))[1].length('F.Cu')         # (what is loaded for it once and for all is not counted)
Wn, wn = ways(board(some))
N, whole = len(Wn.nodes(0)), wn.length('In1.Cu')
LW.Ways.PART = 1 << 17
tracemalloc.start()
far = wn.length('F.Cu')
held = tracemalloc.get_traced_memory()[1]
tracemalloc.stop()
check('17. among many corners: not one table of them all by all is held', N > 1000 and held < 8 * N * N and (far < LW.NONE).all() and (far >= whole).all(), (N, held, 8 * N * N))


def shut(table):
    try:
        table[0] = 0
    except ValueError:
        return True
    return False


wn._tree('F.Cu', False)
wn.crosses('F.Cu', wn.points('F.Cu', 0, 0))
its = [Wn.F, Wn.nodes(0), wn._ways('F.Cu', False)[0], *(v for v in wn._tree('F.Cu', False) if isinstance(v, np.ndarray))]
check('17. ...and to write to what was found is an error', len(its) == 9 and all(shut(v) for v in its), [shut(v) for v in its])

# (the table of the corner before each corner goes once the tree of the ways is made: the same turns are told by that)
bad, bent = [], 0
for L in LAYERS:
    for round_ in (False, True):
        one, two = (Wm.between('A', wm.P, 'B', wm.Q) for _ in range(2))
        two._tree(L, round_)
        for p in range(len(wm.P)):
            for q in range(len(wm.Q)):
                a, b = one.points(L, p, q, round_), two.points(L, p, q, round_)
                bent += a is not None and len(a) > 2
                bad += [(L, round_, p, q)] if (a is None) != (b is None) or a is not None and not np.array_equal(a, b) else []
check('17. ...and every way turns where it did once they are put together', two._ways(L, round_)[2] is None and not bad and bent > 100, (bad[:4], bent))

# ---- 18
rng_ = np.random.default_rng(18)
lines_ = [np.cumsum(rng_.uniform(-0.6, 0.6, (n_, 2)), 0) + rng_.uniform(2, 8, 2) for n_ in (90, 40, 7, 130)]
segs_ = np.concatenate([np.concatenate([l_[:-1], l_[1:]], 1) for l_ in lines_])
segs_[5, 2:] = segs_[5, :2]
U = rng_.uniform(0, 10, (300, 2))
V = U + rng_.uniform(-2, 2, U.shape)
some_ = rng_.choice(len(segs_), 100, replace=False)
U[:50], V[50:80], U[80:100], V[290:] = segs_[some_[:50], :2], segs_[some_[50:80], 2:], segs_[some_[80:]].reshape(-1, 2, 2).mean(1), U[290:]


def pair(a, b, c, d):
    left = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]) >= -1e-9           # noqa: E731
    return left(a, b, c) != left(a, b, d) and left(c, d, a) != left(c, d, b)


want = np.array([[pair(u, v, t[:2], t[2:]) for t in segs_.tolist()] for u, v in zip(U.tolist(), V.tolist())])
check('18. many asked at once are answered as each pair is', np.array_equal(LW.across(U, V, segs_), want) and np.array_equal(LW.across(segs_[:, :2], segs_[:, 2:], np.concatenate([U, V], 1)), want.T)
      and np.array_equal(LW.across(U[:3], V[:3], segs_), want[:3]) and 300 < want.sum() < want.size / 20, int(want.sum()))

# ---- 19
C = (0.0, 0.0)
LINES = {'both turn at one corner and part': (False, [(-2, -0.6), C, (-0.6, 2)], [(0, -2), C, (2, 0)]),
         'one straight on through the corner the other turns at': (False, [(-2, -1), C, (2, 1)], [(-2, 1), C, (-1, 2)]),
         'straight on through each other at a corner of both': (True, [(-2, -1), C, (2, 1)], [(-2, 1), C, (2, -1)]),
         'along one edge, off it on the side it came from': (False, [(-1, 1), C, (3, 0), (4, 1)], [(-1, -1), C, (3, 0), (4, -1)]),
         'along one edge, off it on the other': (True, [(-1, 1), C, (3, 0), (4, -1)], [(-1, -1), C, (3, 0), (4, 1)]),
         'over and back round a thing between': (True, [(-1, 0), (0, 1), (3, 1), (4, 0)], [(-1, 1), (1.5, 0), (4, 1)])}
for what, (want, *two) in LINES.items():
    got = [LW.change_sides(np.array(a[::i], float), np.array(b[::j], float), True) for a, b in (two, two[::-1]) for i, j in itertools.product((1, -1), (1, -1))]
    check(f'19. {what}: they ' + ('cross' if want else 'only touch') + ', whichever is asked and whichever way round each runs', got == [want] * 8, got)

# ---- 20
rng_ = np.random.default_rng(20)
its = [[rng_.integers(0, 90, k) for k in ks] for ks in ((0,), (7,), (3, 0, 40), (200, 200))]
check('20. the points of several lists, each once and in their order', all(np.array_equal(LW.distinct(v, 90), np.unique(np.concatenate(v))) for v in its) and LW.distinct([], 90).dtype == np.int64 and not len(LW.distinct([], 90)))

# ---- 21
apart = [(float(x), float(y), float(x) + 0.4, float(y) + 0.2, 0.2, 'F.Cu') for x, y in rng_.uniform((-1.5, 4.6), (11.5, 9.4), (9, 2))]
told, far_, missed = [], [], 0
for its in (apart, some):
    W21, _w = ways(board(its))
    N21, leap = W21.nodes(0)[::3], W21.leaps(0)
    far_.append(float(leap.max()))
    ask = ~np.eye(len(N21), dtype=bool)
    by_leaps = W21.clear(N21, N21, 0, ask)
    W21._flat, W21.leaps = {}, lambda k: np.ones(W21.F.shape[:2])
    told.append((int((by_leaps != W21.clear(N21, N21, 0, ask)).sum()), len(N21), round(float(by_leaps.mean()), 2)))
    p21 = rng_.uniform(W21.lo + 0.2, W21.hi - 0.2, (4000, 2))
    n21, a21 = leap[tuple(((p21 - W21.lo) / W21.STEP).astype(int).T)], rng_.uniform(0, 2 * np.pi, len(p21))
    for step in range(1, int(n21.max()) + 1):
        on = p21[n21 >= step] + step * LW.FAR * np.stack([np.cos(a21), np.sin(a21)], 1)[n21 >= step]
        on = on[((on > W21.lo) & (on < W21.hi)).all(1) & (n21[n21 >= step] > 1)]
        missed += int((W21.at(on, 0) < LW.FAR - 1e-6).sum())
check('21. every line between two corners is told as by a walk step by step', all(t[0] == 0 and t[1] > 30 and 0.02 < t[2] < 0.98 for t in told) and far_[0] > 3, (told, far_))
check('21. ...and nothing is on the way of a leap', not missed, missed)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
