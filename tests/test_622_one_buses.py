#!/usr/bin/env python3
"""Several buses off one source in one queue of the one search (awx/one_buses.py).

  python3 tests/test_622_one_buses.py

1. two lanes of two buses whose ways meet run on two layers, though each stands in its bus's order as if the other were not there; two whose ways do not
   meet share a layer, though their places in the two orders would have them cross;
2. held to one layer, the meeting costs the cheaper of their dives, once in the whole; where neither can dive one is put off for the other -- and near an end of its own no lane
   can: the change before the place has no room. A field searched without knowing of that says who crosses so, and stays as it is; one that is told has no such crossing, or not all have a way;
3. a passage between things that stand is counted for both buses, by its place on the board;
4. a party on its way to a pad close by, in one bus's order, pays for the lanes of the other whose ways it meets;
5. a pad's track across a lane's way between the parts, on its layer and of another net: whichever of the two comes puts the other off;
6. so does a via that stands on no lattice, on whatever layer the lane passes it, or a pair's second leg.
7. THE LANES THEIR LAYERS KEEP APART (kept_apart), told to each bus's own solve as those it may give no other: two of two buses that come nearer each other than two may
   stand on one layer, between the parts or inside a lattice, on whatever layers they run; none of one bus, none that part, none of the lanes no bus's solve lays, none
   that has to leave its layer for a lane of its own bus; and
   the source array carries them in its state.
8. WHAT THE OTHER BUS'S LANES COST A LANE AT THE LEAST (Choice's `least`) is read of all its ways at once: never more than a way is found to cost once it is asked, the
   same way found as with every way asked by itself, and hardly any asked; the table is made once a few have been (Choice.ASKS).
9. WHERE A BUS BEGINS AT A PART ANOTHER ENDS AT (Search's `inside`) a lane that runs along the edge another bus's goes in at goes over it, whichever way round it runs and
   whichever of the two asks; one that ends before it, on the edge or in the part, does not. What it costs at the least holds there too, and a party on its way to a pad close by
   is in no way of its own net.
"""
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx')]
import lane_ways  # noqa: E402
import lattice_ends as FL  # noqa: E402
import one_buses as OB  # noqa: E402
import one_search as OS  # noqa: E402
from book_by_hand import gone, stand  # noqa: E402
from one_parties import Pad  # noqa: E402

BAD, NCHK = [], [0]
NEXT = ((0, 0),)


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def side(name, layers, x0, y0, ni=10, nj=10, h=0.4):
    n, nl = ni * nj, len(layers)
    go = np.full((4, nl, ni, nj), OS.SHUT)
    for k in range(4):
        go[k, :, 1:-1, 1:-1] = 0.05
    ok = np.array([0 < c // nj < ni - 1 and 0 < c % nj < nj - 1 for c in range(n)])
    edge = [i * nj + j for i in range(ni) for j in range(nj) if i in (0, ni - 1) or j in (0, nj - 1)]
    return OS.Side(name, ni, nj, lambda c: (x0 + h * (c // nj), y0 + h * (c % nj)), layers, layers, go, edge, np.zeros(n, np.int32),
                   [[list(NEXT)]] * nl, [[list(NEXT)]] * nl, [list(NEXT)], lambda net: ok)


class Straight:
    """Passing's way and ask, straight from edge point to edge point; `gate` {passage: (x, y0, y1), room}: those it goes through"""

    def __init__(self, A, B, gate=None):
        self.p, self.q, self.gate = [A.xy(int(c)) for c in A.edge], [B.xy(int(c)) for c in B.edge], gate or {}
        self.at = tuple([s.xy(min(max(c // s.nj, 1), s.ni - 2) * s.nj + min(max(c % s.nj, 1), s.nj - 2)) for c in s.edge.tolist()] for s in (A, B))

    def way(self, L, a, b, round_=False):
        return np.array([self.p[a], self.q[b]], float)

    def gaps(self, L):
        S = np.array([(x, lo, x, hi) for x, lo, hi in self.gate], float).reshape(-1, 4)
        return {(L, g): (n, room, S) for n, (g, room) in enumerate(self.gate.items())}

    def inside(self, a, b):
        return tuple(np.array([v[i]], float) for v, i in zip(self.at, (a, b)))

    def ask(self, L, a, b, asks=None, own=(None, True), second=None):
        (x0, y0), (x1, y1) = self.p[a], self.q[b]
        at = {}
        for (x, lo, hi), room in self.gate.items():
            if min(x0, x1) < x < max(x0, x1) and lo < y0 + (y1 - y0) * (x - x0) / (x1 - x0) < hi:
                at[(L, (x, lo, hi))] = room
        return (asks((), at, (L, self.way(L, a, b), own, None, self.inside(a, b))) if asks else 0.0), (L, False, 0.0, (), at) if at else None


def two(b_y, layers=('F', 'B'), only=None, gate=None, dive=(2.0, 1.0, 12.0), short=False, free=True, apart=5, inside=False):
    """a source and two parts to the east of it, the first straight on, the second `b_y` mm above that; lane a (bus 0) leaves high and lane b (bus 1) low, `apart` rows
    between the two, each by its own row and no other: with the second part above the first their ways cross, with it below they do not. `only` {lane: its
    layers}, `free` False: no place for a change of layer"""
    A, B, C = side('A', layers, 0.0, 0.0), side('B', layers, 12.0, 0.0), side('C', layers, 12.0, b_y)
    lanes, gaps, rows = [], {}, {'a': ((9 + apart) // 2, 5), 'b': ((9 - apart) // 2, 5)}
    for bus, (S, key) in enumerate(((B, 'a'), (C, 'b'))):
        d = Straight(A, S, gate)
        run = np.array([[0.05 * float(np.hypot(p[0] - q[0], p[1] - q[1])) for q in d.q] for p in d.p])
        at = [np.array([0.0 if c == i * s.nj + r else OS.SHUT for c in s.edge]) for s, i, r in ((A, A.ni - 1, rows[key][0]), (S, 0, rows[key][1]))]
        front = lambda lane, at=at: [{L: e + (OS.SHUT if only and L not in only.get(lane.key, layers) else 0.5 * layers.index(L)) for L in layers} for e in at]     # noqa: E731
        order = [np.array([p[1] for p in d.p]), {L: np.array([q[1] + 40.0 * bus for q in d.q]) for L in layers}]          # (each bus's order has a zero of its own)
        g = OS.Gap(A, S, {L: run for L in layers}, front, *order, dive=dive, short=short, passing=d, bus=bus,
                   free=lambda lane, flat, n=run.shape: np.full(n, free))
        ends = [(s, [(4 * s.nj + j, 0.0, [], [])], np.zeros(s.n)) for s, j in ((A, rows[key][0]), (S, rows[key][1]))]
        lanes.append(OS.Lane(key, 1 + bus, ends, 1 + bus))
        gaps[key] = g
    return OS.Search([A, B, C], lanes, gaps, [q.key for q in lanes], log=lambda *a, **k: None, inside=inside)


def on(Q):
    return {k: w and w[1][0] for k, w in Q.way.items()}


# ---- 1
Q, far = two(8.0, dive=(12.0,) * 3), two(-8.0, dive=(12.0,) * 3)
ok, ok2 = Q.run(), far.run()
check('1. two whose ways meet run on two layers, each bus\'s own order knowing nothing of it', ok and sorted(on(Q).values()) == ['B', 'F'] and not Q.crossed() and not Q.meetings('a', Q.way['a']), (ok, on(Q)))
a, b = (dict(far.gap_of[k].stand(far.way[k]))['F'] for k in 'ab')
check('1. two whose ways part share the layer they like best, though their places in the two orders would have them cross', ok2 and on(far) == {'a': 'F', 'b': 'F'} and (a[0] - b[0]) * (a[1] - b[1]) < 0, (ok2, on(far), a, b))

# ---- 2
one = {'a': ('F',), 'b': ('F',)}
Q = two(4.0, only=one, apart=7)
ok, own = Q.run(), None
own = Q.own('a') + Q.own('b')
check('2. held to one layer, with a place for a dive: they meet, at the cheaper of the two dives, once in the whole', ok and on(Q) == {'a': 'F', 'b': 'F'} and abs(Q.total() - own - 2.0) < 1e-9
      and abs(Q.crossed_cost('a') - 2.0) < 1e-9 and Q.in_way('a', Q.way['a']) == set(), (ok, on(Q), Q.total(), own))
Q = two(4.0, only=one, free=False, apart=7)
Q.pen, Q.cu, Q.off_grid = True, {}, {}
Q.set_('b', Q.ask('b'))
w = Q.ask('a')
check('2. ...with none, one must be put off for the other, and it pays that one\'s count', w is not None and Q.in_way('a', w) == {'b'} and abs(w[0] - (Q.alone('a') + Q.p['b'])) < 1e-6, w and (w[0], Q.alone('a')))
Q.p['b'] = 7.0
Q.set_('b', Q.way['b'])
check('2. ...whatever that is', abs(Q.ask('a')[0] - (Q.alone('a') + 7.0)) < 1e-6, Q.ask('a')[0])
# (as they come out of the source: 1.5 and 2 mm from their ends there, where the solve between the buses grants neither a change of layer before the place)
Q = two(8.0, only=one)
Q.pen, Q.cu, Q.off_grid, Q.dives_told = True, {}, {}, True
Q.set_('b', Q.ask('b'))
w = Q.ask('a')
(L, line), = Q.between('a', w)
_m, mine, theirs = OB.meet(OB.pieces(line), OB.pieces(Q.between('b', Q.way['b'])[0][1]))
check('2. ...nor where they meet too near the end of either for the change before it: one is put off', mine.tolist() == theirs.tolist() == [True] and w[5]['dive'] == 2.0 and Q.in_way('a', w) == {'b'},
      (mine, theirs, Q.in_way('a', w)))
got = []
for p in (1.0, 7.0):
    Q.p['b'] = p
    Q.set_('b', Q.way['b'])
    got.append(Q.ask('a')[0] - Q.alone('a'))
check('2. ...at what that one costs, and never for less than the dive', np.allclose(got, (2.0, 7.0)), got)
# (a dive cheaper than the other layer: they cross by one where it has room, and where it has none one goes to the other layer, if it can)
got = []
for b_y, apart, may in ((4.0, 7, None), (8.0, 5, None), (8.0, 5, one)):
    Q, T_ = (two(b_y, dive=(0.5, 0.5, 12.0), apart=apart, only=may) for _ in range(2))
    T_.dives_told = True
    ok, was = Q.run(), dict(Q.way)
    got.append((ok, sorted(on(Q).values()), Q.no_room(), all(Q.way[k] is was[k] for k in was), T_.run(), sorted(v for v in on(T_).values() if v), T_.no_room()))
check('2. a field that has settled says who crosses so, and stands as it did; told of it from the start none does, or not all have a way', got ==
      [(True, ['F', 'F'], [], True, True, ['F', 'F'], []), (True, ['F', 'F'], ['a', 'b'], True, True, ['B', 'F'], []), (True, ['F', 'F'], ['a', 'b'], True, False, ['F'], [])], got)
over = [OB.pieces([(x, -5.0), (x, 5.0)]) for x in (5.0, 8.0, 12.0)]
got = OB.meet(OB.pieces([(0.0, 0.0), (2.0, 0.0), (10.0, 0.0)]), tuple(map(np.concatenate, zip(*over))))
check('2. ...where one way meets others, and whether too near an end of either, by how far along each it is', [v.tolist() for v in got] == [[0, 1], [False, True], [False, False]], got)
got = OB.meet(OB.pieces([(0.0, 2.0), (0.0, 4.0), (10.0, 4.0)]), OB.pieces([(0.0, -4.0), (0.0, 8.0)]))
check('2. ...of two that run a while one on the other, where they part', [v.tolist() for v in got] == [[0], [True], [False]], got)

# ---- 3
for room, want in ((1.0, {'b'}), (2.0, set())):
    Q = two(0.0, only=one, gate={(8.0, -20.0, 20.0): room})
    Q.pen, Q.cu, Q.off_grid = True, {}, {}
    Q.set_('b', Q.ask('b'))
    w = Q.ask('a')
    check(f'3. a passage with room for {room:.0f}: ' + ('the other bus\'s lane there is put off' if want else 'both go through'), w is not None and Q.in_way('a', w) - (set(Q.meetings('a', w)) - want) == want, (w and w[0], Q.in_way('a', w)))

# ---- 4
Q = two(8.0, only=one)
Q.pen, Q.cu, Q.off_grid = True, {}, {}
Q.set_('b', Q.ask('b'))
A = Q.sides[0]
pad, U = (5.5, 1.0), [A.xy(int(c)) for c in A.edge]
goal = OS.Goal('F', np.zeros(len(U)), None, Q.gap_of['a'], lambda i: [pad], None, 0.0, [])
Q.others['p'] = types.SimpleNamespace(goal=goal, side=A)
got, line = Q.meets_from('p'), Q.between('b', Q.way['b'])[0][1]


def meet(u, p, a, b):
    """do the straights u-p and a-b meet: the two places along them, solved for"""
    M = np.array([[p[0] - u[0], a[0] - b[0]], [p[1] - u[1], a[1] - b[1]]])
    if abs(np.linalg.det(M)) < 1e-12:
        return False
    s_, t_ = np.linalg.solve(M, [a[0] - u[0], a[1] - u[1]])
    return 0 <= s_ <= 1 and 0 <= t_ <= 1


got[[u == tuple(line[0]) for u in U]] = 0.0            # (from the very point the lane leaves by: its copper stands there)
want = np.array([meet(u, pad, *line) and u != tuple(line[0]) for u in U])
check('4. a party to a pad close by pays the other bus\'s lane from every edge point whose straight way there meets it', want.any() and not want.all() and np.array_equal(got > 0, want)
      and set(got[want]) == {Q.p['b']}, [(u, float(g), bool(v)) for u, g, v in zip(U, got, want) if (g > 0) != v][:5])

# (a lane that goes round the part runs along the very edge the party leaves by: across its last step, whichever way it runs)
i, j = A.ni - 1, A.nj // 2
c = i * A.nj + j
e, out = int(np.flatnonzero(A.edge == c)[0]), (A.xy(c)[0] + 3.0, A.xy(c)[1])
goal = OS.Goal('F', np.zeros(len(U)), None, Q.gap_of['a'], lambda q: [(A.xy(int(A.edge[q]))[0] + 0.1, A.xy(int(A.edge[q]))[1]), out], None, 0.0, [])
Q.others['p'] = types.SimpleNamespace(goal=goal, side=A)
w = (0.0, None, None, None, [(0, c - 2 * A.nj), (0, c - A.nj), (0, c)], (0, e))
got = []
for y0, y1 in ((-1.0, 1.0), (1.0, -1.0)):
    run = np.array([[A.xy(c)[0], A.xy(c)[1] + y0, A.xy(c)[0], A.xy(c)[1] + y1]])
    Q._laid, Q._still = {'F': (run, np.zeros(1, int), ['b'], OB.pieces(run.reshape(-1, 2))[1:])}, (None, {})
    got.append((set(Q.meetings('p', w)), bool(Q.meets_from('p')[e]), set(Q.meetings('p', (*w[:4], [(1, c - A.nj)] + w[4][1:], w[5])))))
check('4. ...and a lane round the part, along the edge it leaves by, lies across its way out', got == [({'b'}, True, {'b'})] * 2, got)
Q._laid, Q._still = None, (None, {})

# ---- 5
Q = two(8.0, only=one)
Q.pen, Q.cu, Q.off_grid = True, {}, {}
w = Q.ask('a')
Q.set_('a', w)
(L, pts), = Q.between('a', w)
mid, d = (pts[0] + pts[1]) / 2, np.array([0.0, 0.6])
for what, net, layer, at, want in (('across it', 9, 'F', mid, {'a'}), ('of its own net', 1, 'F', mid, set()), ('on another layer', 9, 'B', mid, set()), ('beside it', 9, 'F', mid + (0.0, 2.0), set())):
    pad = OS.Pad(('pad', what), net, [(0.0, None, None, None, tuple(at + d), ())], layer, tuple(at - d), [], 0.2)
    Q.others[pad.key], Q.p[pad.key] = pad, 3.0
    track = [(tuple(at - d), tuple(at + d))]
    Q.lines[layer][pad.key], Q._still = (net, track), (None, {})
    stand(Q, pad.key, [net], [(layer, track)])
    got = Q.ways_over(pad.key, layer, track), Q.tracks_over('a', L, pts), Q.in_way('a', w), Q.beside((), (), 'a', (), (L, pts))
    del Q.lines[layer][pad.key], Q.others[pad.key]
    gone(Q, pad.key)
    p_ = {pad.key} if want else set()
    check(f'5. a pad\'s track {what}: ' + ('each is in the other\'s way, at its count' if want else 'neither is'), got == (want, p_, p_, 3.0 if want else 0), got)

# (whom the ways of a pad that hangs on a lane cross: asked of one party and all of them at once, as of each way by itself)
rng_ = np.random.default_rng(5)


def told_alike(what, leg, net, L='F'):
    """a pad on leg `leg` of lane a, a hundred ways round about its line, other pads' tracks and a via beside it: {party: how many of them cross it}, None where the two askings differ. Then two
    of the parties move, and what is remembered of the ways is as they are asked anew"""
    k, at = ('pad', what), mid + (0.1, -0.5)
    ways = [(0.0, A, i, None, tuple(xy), (), tuple(turn) if i % 2 else None) for i, (xy, turn) in enumerate(zip((mid + rng_.uniform(-1.6, 1.6, (90, 2))).tolist(), (mid + rng_.uniform(-0.8, 0.8, (90, 2))).tolist()))]
    Q.others[k] = OS.Hang(k, net, ways, L, tuple(at), [], 0.2, 'a', leg, 0, {A: np.zeros(A.n)})
    ls = {('pad', 'X'): (9, [(tuple(mid + (0.5, -1.0)), tuple(mid + (0.6, 0.4))), (tuple(mid + (0.6, 0.4)), tuple(mid + (1.0, 0.8)))]), ('pad', 'Y'): (net, [(tuple(mid + (-0.5, -1.0)), tuple(mid + (-0.5, 1.0)))])}
    for o, its in ls.items():
        Q.others[o], Q.lines[L][o] = OS.Pad(o, its[0], [], L, its[1][0][0], [], 0.2), its
        stand(Q, o, its[:1], [(L, its[1])])
    Q.others['V9'], Q.off_vias['V9'] = OS.Pad('V9', 9, [], 'B', tuple(mid), [], 0.2), [(tuple(mid + (-0.9, 0.2)), 0.35)]
    stand(Q, 'V9', [9], vias=Q.off_vias['V9'])
    alone = lambda: [Q.crosses(k, (0.0, (), None, 'a', None, None, i)) for i in range(len(ways))]          # noqa: E731
    its, got = alone(), {}
    U = np.array([(*p, *q, i) for i in range(len(ways)) for t in (Q.others[k].track(i),) for p, q in zip(t, t[1:])], float)
    for o in [*Q.lanes, *ls, 'V9', k]:
        got[o] = {int(i) for i in U[Q.crosses_it(k, o, U[:, :2], U[:, 2:4]), 4]}
        got[o] = len(got[o]) if got[o] == {i for i, f in enumerate(its) if o in f} else None
    met = Q.remembered(k)
    for i, f in enumerate(its):
        met.get(i), met.put(i, Q.others[k].track(i), set(f))
    Q.lines[L][('pad', 'X')], Q.off_vias = (9, [(tuple(mid + (-0.2, -1.0)), tuple(mid + (-0.3, 0.4)))]), {}
    Q.moved += [('pad', 'X'), 'V9']
    stand(Q, ('pad', 'X'), [9], [(L, Q.lines[L][('pad', 'X')][1])])
    gone(Q, 'V9')
    again = Q.remembered(k)
    new = alone()
    got['remembered'] = again is met and [again.get(i) for i in range(len(ways))] == new and new != its
    gone(Q, *ls)
    for o in [k, *ls, 'V9']:
        Q.lines[L].pop(o, None), Q.others.pop(o)
    return got


its_1, its_9 = told_alike('one', 0, 1), told_alike('one', 0, 9)
check('5. whom the ways of a pad cross, asked of one party for all of them: as of each by itself; and remembered, those alone asked anew that moved', None not in (*its_1.values(), *its_9.values())
      and its_1[('pad', 'X')] > 9 and its_1['V9'] > 2 and not its_1[('pad', 'Y')] and not its_1[('pad', 'one')] and not its_1['a'] and its_9['a'] > 9 and its_1['remembered'], (its_1, its_9))

# (a pad on one leg of a pair: the other leg is no way across either)
lane, was = Q.lanes['a'], Q.second
Q.lanes['a'], Q.untold['a'], Q.pairs = types.SimpleNamespace(legs=2, net=1, leg=types.SimpleNamespace(net=2, key='a2'), key='a'), True, ['a']
Q.second = lambda k, w: [pts + (0.0, 0.3)]
got = {}
for leg, net in ((0, 1), (1, 2)):
    for what, a_, b_ in (('from its own side', mid + (0.0, -0.6 if not leg else 0.9), mid + (0.0, 0.0 if not leg else 0.3)), ('across the other', mid + (0.0, 0.9 if not leg else -0.6), mid + (0.0, -0.1 if not leg else 0.4))):
        h = OS.Hang(('pad', what), net, [], 'F', tuple(a_), [], 0.2, 'a', leg, 0, {})
        Q.others[h.key] = h
        got[leg, what] = Q.ways_over(h.key, 'F', [(tuple(a_), tuple(b_))])
        del Q.others[h.key]
its_2 = [told_alike('two', leg, net) for leg, net in ((0, 1), (1, 2))]
# (...nor passes before the tips where the pair comes out, on its layer: its way between the parts, drawn taut along the part's edge, says nothing of that)
w = Q.way['a']
s_, (pts_, _v) = lane.ends[0][0], w[2][0]
tip = np.array(s_.xy(pts_[-1][1]), float)
Q.lanes['a'] = types.SimpleNamespace(legs=2, net=1, ends=[lane.ends[0]], leg=types.SimpleNamespace(net=2, key='a2', ends=[lane.ends[0]]), key='a', out=[lambda c: (0.0, 1.2)])
Q.way['a'], Q.untold['a'] = (*w[:5], {**w[5], 'leg': ([w[2][0]],)}), True
Q.second = lambda k, w: []
Q.bar, tips = 0.2, {}
its_2 += [told_alike('two', leg, net, w[1][0]) for leg, net in ((0, 1), (1, 2))]
for leg, net in ((0, 1), (1, 2), (0, 9)):
    for what, dy, L in (('before the tips', 0.3, w[1][0]), ('past where they turn', 1.6, w[1][0]), ('on another layer', 0.3, 'B' if w[1][0] == 'F' else 'F')):
        k = ('pad', what)
        Q.others[k] = OS.Hang(k, net, [], L, tuple(tip + (-2.0, dy)), [], 0.2, 'a', leg, 0, {}) if net != 9 else OS.Pad(k, net, [], L, tuple(tip + (-2.0, dy)), [], 0.2)
        ls = [(tuple(tip + (-2.0, dy)), tuple(tip + (2.0, dy)))]
        Q.lines[L][k] = (net, ls)
        tips[net, what] = Q.before(k, L, ls), Q.shut_out('a', Q.way['a'])
        if net != 9:
            tips[net, 'a via', what] = Q.on_tip(k, tip + (0.0, dy), (0.2, 0.3, 0.35, 0.6)), Q.on_tip(k, tip + (0.4, dy), (0.2, 0.3, 0.35, 0.6))
        del Q.lines[L][k], Q.others[k]
check('5. ...nor before the tips where the pair comes out, on its layer: a pad of the pair\'s own, for the leg it does not hang on; another\'s, which the pair puts off as well',
      all(got == ({'a'} if what == 'before the tips' else set(), {('pad', what)} if what == 'before the tips' and net == 9 else set())
          for (net, *kind), got in tips.items() if len(kind) == 1 for what in kind), tips)
check('5. ...and its via stands clear of there, on whatever layer', all(got == (what != 'past where they turn', False) for (net, *kind), got in tips.items() if len(kind) == 2 for what in kind[1:]), tips)
check('5. ...the same on either leg of a pair, and where it comes out', all(None not in t.values() and t['remembered'] for t in its_2) and all(t['a'] for t in its_2[:2]), its_2)
Q.way['a'], Q.untold['a'] = w, True
Q.lanes['a'], Q.second, Q.pairs = lane, was, []
check('5. ...a pad that hangs on one leg of a pair comes to it from its own side, not across the pair\'s other leg', got == {(0, 'from its own side'): set(), (0, 'across the other'): {'a'},
      (1, 'from its own side'): set(), (1, 'across the other'): {'a'}}, got)

# ---- 6
u, n_ = (pts[1] - pts[0]) / np.hypot(*(pts[1] - pts[0])), np.array([-(pts[1] - pts[0])[1], (pts[1] - pts[0])[0]]) / np.hypot(*(pts[1] - pts[0]))
BARS = (0.2, 0.3, 0.35, 0.6)
ON = [(A, BARS, np.array([A.xy(i * A.nj)[0] for i in range(A.ni)]), np.array([A.xy(j)[1] for j in range(A.nj)]))]
for what, net, at, want in (('nearer it than a lane may pass', 9, mid + 0.34 * n_, True), ('a hair farther', 9, mid + 0.36 * n_, False), ('of its own net', 1, mid, False),
                            ('past its end', 9, pts[1] + 0.36 * u, False)):
    for kind in ('at the pad a ball goes to', 'a pad\'s own'):
        if kind == 'a pad\'s own':
            k, w2 = ('pad', 'V'), (0.0, (), None, None, None, None, 0)
            Q.others[k] = OS.Pad(k, net, [(0.0, None, None, None, tuple(at), ())], 'B', tuple(at + (0.0, 9.0)), ON, 0.2)
        else:
            k, w2 = 'V', (0.0, (), 0, None, (), None)
            end = [tuple(at)], tuple(at)
            Q.others[k] = OS.Agent(k, net, A, [], goal=OS.Goal('B', np.zeros(len(U)), None, Q.gap_of['a'], None, end, 1.0, ON))
        Q.p[k], Q.off_vias[k] = 3.0, Q.alone_at(k, w2)
        stand(Q, k, [net], vias=Q.off_vias[k])
        got = Q.off_vias[k][0][1], Q.in_way('a', w), Q.beside((), (), 'a', (), (L, pts)), 'a' in Q.in_way(k, w2)
        del Q.off_vias[k], Q.others[k]
        gone(Q, k)
        check(f'6. a via on no lattice, {kind}, {what} on another layer: ' + ('each is in the other\'s way, at its count' if want else 'neither is'),
              got == (0.35, {k} if want else set(), 3.0 if want else 0, want), got)
# (a pair's second leg passes too near where the first does not)
k = 'V'
Q.others[k] = OS.Agent(k, 9, A, [], goal=OS.Goal('B', np.zeros(len(U)), None, Q.gap_of['a'], None, ([tuple(mid + 0.7 * n_)] * 2, tuple(mid + 0.7 * n_)), 1.0, ON))
Q.p[k], Q.off_vias[k] = 3.0, [(tuple(mid + 0.7 * n_), 0.35)]
stand(Q, k, [9], vias=Q.off_vias[k])
got = Q.beside((), (), 'a', (), (L, pts, (None, True), None)), Q.beside((), (), 'a', (), (L, pts, (None, True), pts + 0.4 * n_))
check('6. ...or of a pair\'s second leg alone', got == (0, 3.0), got)
Q.set_('a', w)
Q.others[k] = OS.Agent(k, 9, A, [], goal=OS.Goal('B', np.zeros(len(U)), None, Q.gap_of['a'], None, ([tuple(mid)], tuple(mid)), 1.0, ON))
Q.set_(k, (0.0, (), 0, None, (), None), [])
there = k in Q.off_vias
Q.off(k)
check('6. ...it stands there as long as the party is laid so', there and k not in Q.off_vias)

# ---- 7
def lay(Q):
    Q.log = lambda *a, **k: None
    return Q.run()


DEAR = (12.0,) * 3
got = {}
for what, kw in (('cross on two layers', {'b_y': 8.0, 'dive': DEAR}), ('cross on one, by a dive', {'b_y': 4.0, 'apart': 7, 'only': {'a': ('F',), 'b': ('F',)}}), ('part', {'b_y': -8.0, 'dive': DEAR})):
    Q = two(**kw)
    got[what] = lay(Q), len(set(on(Q).values())), Q.kept_apart(0.2)
check('7. two of two buses whose ways cross, laid on two layers, are both kept to them', got['cross on two layers'] == (True, 2, {'a', 'b'}), got)
check('7. ...laid on one, where one dives, they are not: their layers keep nothing apart', got['cross on one, by a dive'] == (True, 1, set()), got)
check('7. ...nor two whose ways part', got['part'] == (True, 1, set()), got)
Q = two(8.0, dive=DEAR)
lay(Q)
check('7. ...nor two of which one is laid by no bus\'s solve', Q.kept_apart(0.2, {'b'}) == set(), Q.kept_apart(0.2, {'b'}))
out_of_order, Q.crossed = Q.crossed, lambda: [('a', 'c')]
check('7. ...nor one out of order with a lane of its own bus on the layer they share: one of the two has to leave it', Q.kept_apart(0.2) == {'b'}, Q.kept_apart(0.2))
Q.crossed = out_of_order
Q.gap_of['a'].bus = Q.gap_of['b'].bus
check('7. ...nor two of one bus', Q.kept_apart(0.2) == set(), Q.kept_apart(0.2))
# (side by side on two layers, never crossing: by how near)
Q = two(-8.0, dive=DEAR, only={'a': ('F',), 'b': ('B',)})
lay(Q)
near = min(float(OB.to_line(p, q).min()) for p, q in ((Q.whole_line('a')[0], Q.whole_line('b')[0]), (Q.whole_line('b')[0], Q.whole_line('a')[0])))
check('7. ...two side by side by how near each other they come', Q.kept_apart(near - 0.01) == set() and Q.kept_apart(near + 0.01) == {'a', 'b'}, near)
# (inside a lattice: a's run on its second layer passes over b's, though the two part from the edge on)
w = Q.way['a']
its, of_b = w[2][0][0], [c for r, c in Q.way['b'][2][0][0] if r == Q.way['b'][2][0][0][-1][0]]
Q.way['a'] = (*w[:2], [([(0, its[0][1])] + [(1, c) for c in of_b[:1] + [c for _r, c in its]], its[0][1]), *w[2][1:]], *w[3:])
check('7. ...and two of which one runs over the other inside a lattice', Q.kept_apart(min(0.05, near - 0.01)) == {'a', 'b'}, near)
R = types.SimpleNamespace(routes={}, occ={}, vias={}, resv=types.SimpleNamespace(match={}), ver=0, coupled={}, let={}, told=None, kept_apart=frozenset({'a'}), lat=types.SimpleNamespace(back=lambda v: None))
kept = FL.state(R)
R.kept_apart = frozenset()
FL.restore(R, kept)
check('7. ...the source array takes them along in its state', R.kept_apart == {'a'}, R.kept_apart)

# ---- 8
class Straights:
    """a LaneTree of one way each: straight on"""
    def __init__(self, its):
        self.its = its

    def meets_lines(self, S):
        return OB.across(self.its[:, :2], self.its[:, 2:], S).any(1)

    def meets_points(self, at, r):
        return np.array([any(OS.seg_near(u[:2], u[2:], v, v, x) for v, x in zip(at.tolist(), r)) for u in self.its.tolist()])


def least(self, L, met, off=(), rows=slice(None)):
    """Passing.least on straight ways"""
    out = np.zeros((len(self.p), len(self.q)))
    for w, things in off:
        for a, p in enumerate(self.p):
            its = np.concatenate([np.repeat([p], len(self.q), 0), self.q], 1).astype(float)
            out[a] += w * np.any([hit(it)(Straights(its)) for _j, it, hit in things], 0)
    for _j, line, w in met:
        for a, p in enumerate(self.p):
            hit = OB.across(np.repeat([p], len(self.q), 0).astype(float), np.array(self.q, float), line).any(1)
            out[a] += np.where(hit, np.broadcast_to(w, out.shape)[a], 0.0)
    return out[rows]


got, high = [], []
OS.Choice.ASKS, asks = 2, OS.Choice.ASKS
for layers_of, free, short, pen, p_b in ((None, True, False, True, 1.0), (one, True, False, True, 1.0), (one, False, False, True, 5.0), (one, True, True, True, 9.0), (None, False, False, False, 3.0)):
    found = []
    for bound in (False, True):
        Q = two(8.0, only=layers_of, free=free, short=short)
        for g in Q.gap_of.values():
            # (every place of the two edges a lane's: some of the ways meet the other lane and some do not)
            g.front = lambda lane, f=g.front: [{L: np.where(v >= OS.NONE, 0.37 * np.arange(len(v)) % 1.1, v) for L, v in e.items()} for e in f(lane)] if lane.key == 'a' else f(lane)
            if bound:
                g.passing.least = types.MethodType(least, g.passing)
        Q.pen, Q.cu, Q.off_grid, Q.pres, Q.p['b'] = pen, {}, {}, 2.5, p_b
        Q.set_('b', Q.ask('b'))
        asked, was = [], Q.gap_of['a'].passes
        Q.gap_of['a'].passes = lambda L, a, b, *r: (asked.append((L, a, b)), was(L, a, b, *r))[1]
        if bound:
            g = Q.gap_of['a']
            for L in ('F', 'B'):
                n = np.ones(g.run[L].shape, bool) if free else np.zeros(g.run[L].shape, bool)
                low = Q.at_least('a')(L, n, g.dive[0])
                high += [(L, a, b) for a in range(0, n.shape[0], 5) for b in range(0, n.shape[1], 5)
                         if low[a, b] > Q.meeting('a', (L, g.passing.way(L, a, b), (g.dive[0] if free else None, short))) + 1e-9]
        w = Q.ask('a')
        found.append((round(w[0], 9), w[1], w[4], len(asked)))
    got.append(found)
OS.Choice.ASKS = asks
check('8. what a lane pays for the other bus\'s at the least is never more than the way costs once asked', not high, high[:4])
check('8. ...the same way is found, at the same price', all(x[:3] == y[:3] for x, y in got), got)
check('8. ...and hardly one of the ways asked before is asked', sum(y[3] for _x, y in got) * 5 < sum(x[3] for x, _y in got), [(x[3], y[3]) for x, y in got])
# (two parts and one bus; a pad's track across most of a's ways, a via beside others -- of one pad, that both do is put off once --, and a passage that b fills)
got, high, exact, OS.Choice.ASKS = [], [], [], 2
for pen in (True, False):
    found = []
    for bound in (False, True):
        Q = two(-8.0, gate={(6.0, -4.0, 1.37): 1.0})
        for g in Q.gap_of.values():
            g.front = lambda lane, f=g.front: [{L: np.where(v >= OS.NONE, 0.37 * np.arange(len(v)) % 1.1, v) for L, v in e.items()} for e in f(lane)] if lane.key == 'a' else f(lane)
            if bound:
                g.passing.least = types.MethodType(least, g.passing)
        Q.pen, Q.cu, Q.off_grid, Q.pres = pen, {}, {}, 2.5
        Q.set_('b', Q.ask('b'))
        for o, net, p in (('p', 9, 3.0), ('r', 9, 4.0), ('mine', Q.lanes['a'].net, 50.0)):
            Q.others[o], Q.p[o] = object.__new__(Pad), p
            Q.others[o].net = net
        Q.lines['F']['p'], Q.lines['F']['mine'] = (9, [((4.5, -0.5), (4.5, 3.6)), ((4.5, 3.6), (5.0, 3.9))]), (Q.lanes['a'].net, [((3.0, -9.0), (3.0, 9.0))])
        Q.off_vias = {'p': [((8.0, 2.0), 0.3)], 'r': [((8.0, 0.2), 0.3)], 'mine': [((8.0, 1.0), 9.0)]}
        for o in Q.off_vias:
            stand(Q, o, [Q.others[o].net], [('F', Q.lines['F'][o][1])] if o in Q.lines['F'] else (), Q.off_vias[o])
        g, asked = Q.gap_of['a'], []
        was = g.passes
        g.passes = lambda L, a, b, *r: (asked.append((L, a, b)), was(L, a, b, *r))[1]
        if bound:
            for L in ('F', 'B'):
                n = np.ones(g.run[L].shape, bool)
                low = Q.at_least('a')(L, n, g.dive[0])
                for a in range(n.shape[0]):
                    for b in range(n.shape[1]):
                        x = g.passing.ask(L, a, b, lambda sh, at, line: Q.beside(sh, [], 'a', at, line) + Q.meeting('a', line), (g.dive[0], False))[0]
                        high += [(L, a, b, low[a, b], x)] if low[a, b] > x + 1e-9 else []
                        exact.append(abs(low[a, b] - x) < 1e-9 and x)
        w = Q.ask('a')
        found.append((round(w[0], 9), w[1], w[4], len(asked)))
    got.append(found)
OS.Choice.ASKS = asks
check('8. ...with the pads whose tracks lie across its ways or whose vias stand in them, and the lanes in a passage it finds no room in: never more than the way costs, and here just that',
      not high and all(x is not False for x in exact) and len({x for x in exact}) > 5, (high[:4], sorted({round(float(x), 3) for x in exact})))
check('8. ...the same way at the same price, for a third of the asking at the most', all(x[:3] == y[:3] and y[3] * 3 <= x[3] for x, y in got), got)

# ---- 9
down, got = OB.pieces([(0.0, -4.0), (0.0, 8.0)]), []
for x in (-0.4, 0.4):
    got.append([v.tolist() for v in OB.meet(OB.pieces([(x, 2.0), (0.0, 2.0), (0.0, 4.0), (10.0, 4.0)], (True, False)), down, True)])
check('9. of two that run a while one on the other: where the one comes to it, from the edge of its part on; not where it leaves on the side it came from', got[0] == [[0], [True], [False]]
      and len(got[1][0]) % 2 == 0, got)
Q = two(-8.0, only=one, inside=True)
Q.pen, Q.cu, Q.off_grid = True, {}, {}
w = Q.ask('a')
Q.set_('a', w)
Q.set_('b', Q.ask('b'))
S = Q.sides[0]
(x, y), got = S.xy(int(S.edge[w[4][0]])), {}
for what, run in (('along it', [(x, y - 1.2), (x, y + 1.2)]), ('along it and off', [(x + 1.0, y - 2.0), (x, y - 1.2), (x, y + 1.2), (x + 1.0, y + 2.0)]), ('ends before it', [(x, y - 1.2), (x, y - 0.4)]),
                  ('ends in the part before it', [(x, y - 1.2), (x, y - 0.4), (x - 0.4, y - 0.4)])):
    for pts in (run, run[::-1]):
        pts = np.array(pts, float)
        Q._laid, Q._still = None, (None, {})
        of_b = [j for j, _two in Q.met('b', 'F', pts, Q.leave('a'), (False, False))]
        Q._laid, Q._still = {True: {'F': (OB.pieces(pts)[0], np.zeros(len(pts) - 1, int), ['b'], OB.pieces(pts)[1:])}}, (None, {})
        stand(Q, 'b', Q.nets('b'), ways=[('F', pts)], lane=True)
        got.setdefault(what, []).append((of_b, list(Q.meetings('a', w))))
yes, no = [(['a'], ['b'])] * 2, [([], [])] * 2
check('9. a lane that runs along the edge where another bus\'s goes in goes over it, whichever way round it runs and whichever of the two asks, and one that ends before it does not',
      got == {'along it': yes, 'along it and off': yes, 'ends before it': no, 'ends in the part before it': no}, got)
high = []
for b_y in (8.0, -8.0):
    for free in (True, False):
        Q = two(b_y, free=free, inside=True)
        g = Q.gap_of['a']
        for v in Q.gap_of.values():
            v.passing.least = lambda L, met, off=(), rows=slice(None), p=v.passing: sum((np.where([[lane_ways.change_sides(np.concatenate([i_, [a_, b_], o_]), np.concatenate([line[:1, :2], line[:, 2:]]), True) for q, b_ in enumerate(p.q)
                                                               for i_, o_ in (p.inside(n, q),)] for n, a_ in enumerate(p.p)], w_, 0.0) for _j, line, w_ in met), np.zeros((len(p.p), len(p.q))))[rows]
        Q.pen, Q.cu, Q.off_grid = True, {}, {}
        Q.set_('b', Q.ask('b'))
        for L in g.run:
            low = Q.at_least('a')(L, np.full(g.run[L].shape, free), g.dive[0])
            high += [(L, a, b) for a in range(0, low.shape[0], 5) for b in range(0, low.shape[1], 5)
                     if low[a, b] > Q.meeting('a', (L, g.passing.way(L, a, b), (g.dive[0] if free else None, False), None, g.passing.inside(a, b))) + 1e-9]
check('9. ...and what a lane pays for the other bus\'s at the least is there too no more than any way of its is found to cost', not high, high[:4])
A, pad = Q.sides[0], (5.5, 1.0)
U = [A.xy(int(c)) for c in A.edge]
Q.others['p'] = types.SimpleNamespace(goal=OS.Goal('F', np.zeros(len(U)), None, Q.gap_of['a'], lambda i: [pad], None, 0.0, []), side=A, net=9)
got = [bool(Q.meets_from('p').any())]
Q.others['p'].net = Q.lanes['b'].net
got.append(bool(Q.meets_from('p').any()))
check('9. ...a party to a pad close by pays there for the lanes of the other bus whose ways it meets, but for none of its own net', got == [True, False], got)
Q._laid, Q._still = None, (None, {})

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
