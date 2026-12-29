#!/usr/bin/env python3
"""A part read plainly for the one search (awx/one_search.py: Side.joins; awx/one_parties.py): what the parties that are no lane may do with
copper of their own net.

  python3 tests/test_622_one_parties.py

1. copper of one net is no obstacle to its own: a pin's way ends at a place for a via or on whatever copper of its net stands -- one via
   for two pins or three, and who holds it, put off, takes along whoever hangs on it; the holes of two vias of one net keep apart all the
   same; two nets share nothing;
2. a pin starts at either end of its pad: the track inside it costs nothing;
3. a search that goes on from the ways another left (go_on) lays a party again whose way is none of those it may choose from any more, and leaves the rest;
4. what a pad's track comes too near among the lines that stand on no lattice is asked of those near it alone (lines_near), and is who it was asked of all, in the order they stand in,
   whoever is laid or taken off between.
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def side(name, ni, nj, layers, x0=0.0, shut=(), cut=(), step=0.2, tt=((0, 0),), tv=(((0, 0),), ((0, 0),)), vv=((0, 0),), places=None):
    """a lattice of unit steps: `shut` {(layer row, c)} no track there, `cut` {(layer row, c, way)} no step out of c that way"""
    n, nl = ni * nj, len(layers)
    go = np.full((4, nl, ni, nj), OS.SHUT)
    for k, (a, b) in enumerate(OS.WAYS):
        for r in range(nl):
            for c in range(n):
                i, j = divmod(c, nj)
                if 0 < i < ni - 1 and 0 < j < nj - 1 and (r, (i + a) * nj + j + b) not in shut and (r, c, k) not in cut:
                    go[k, r, i, j] = step
    ok = np.zeros(n, bool)
    for c in (places if places is not None else range(n)):
        i, j = divmod(c, nj)
        ok[c] = 0 < i < ni - 1 and 0 < j < nj - 1
    edge = [i * nj + j for i in range(ni) for j in range(nj) if i in (0, ni - 1) or j in (0, nj - 1)]
    return OS.Side(name, ni, nj, lambda c: (x0 + c // nj, c % nj), layers, layers, go, edge, np.zeros(n, np.int32),
                   [[list(tt)]] * nl, [[list(tv[0 if r == 0 else 1])] for r in range(nl)], [list(vv)], lambda net: ok)


# ---- 1. a side read plainly: copper of one net joins
def pins(joins, places, starts_, nets, shut=(), n=9, vv=None, tt=((0, 0),)):
    """a one-part search with no lane: each party its start points {name: [c]}, all of its part's `places` to walk to"""
    hole = vv or [(a, b) for a in range(-3, 4) for b in range(-3, 4) if a * a + b * b < 10]
    S = side('J', n, n, ['P', 'Q'], shut=shut, places=places, vv=hole, tt=tt,
             tv=([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)],) * 2, step=0.1)
    S.joins = joins
    S.agents = []
    for i, (nm, cs) in enumerate(starts_.items()):
        w = np.zeros(S.n, bool)
        w[list(places)] = True
        S.agents.append(OS.Agent(nm, nets[nm], S, [], start=[(c, 0.0, cs[:k], []) for k, c in enumerate(cs)], walk=w, serves=(nm,)))
    s = OS.Search([S], [], {}, [], log=lambda *a, **k: None)
    return S, s, s.rounds() or s.turns(lim=400)


at = lambda i, j: i * 9 + j         # noqa: E731
two = {'a': [at(4, 3)], 'b': [at(4, 5)]}
box = [(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)]       # (a track keeps two others' points off)
S, s, ok = pins(True, [at(2, 4)], two, {'a': 7, 'b': 7}, tt=box)
vias = [w[2] for w in s.way.values() if w[2] is not None]
lean = [k for k, w in s.way.items() if w[3] is not None]
check('1. two pins of a net with one place between them: one via, the other ends on its copper', ok and vias == [at(2, 4)] and len(lean) == 1
      and s.way[lean[0]][4][-1][1] in s.trunk(s.way[lean[0]][3]), {k: (w[2], w[3]) for k, w in s.way.items() if w})
S, s, ok = pins(True, [at(2, 4)], two, {'a': 7, 'b': 8})
check('1. ...of two nets: one waits, no via shared', not ok and sum(w is not None for w in s.way.values()) == 1, s.way)
wall = [(0, at(i, 4)) for i in range(9)]
S, s, ok = pins(True, [at(2, 3), at(2, 5), at(6, 5)], two, {'a': 7, 'b': 7}, shut=wall)
got = sorted(w[2] for w in s.way.values() if w)
check('1. two vias of ONE net keep their holes apart all the same: walled from each other, the second takes the farther place',
      ok and got == [at(2, 3), at(6, 5)], got)
S, s, ok = pins(True, [at(1, 4)], {'a': [at(5, 2)], 'b': [at(5, 4)], 'c': [at(5, 6)]}, dict.fromkeys('abc', 7))
one = [k for k, w in s.way.items() if w[2] is not None]
check('1. three pins of a net on one place: one via, no way of theirs crosses another', ok and len(one) == 1
      and all(set(c for _r, c in s.way[k][1]) & set(c for _r, c in s.way[o][1]) <= {s.way[k][4][-1][1], s.way[o][4][-1][1]} for k in s.way for o in s.way if k < o),
      {k: (w[2], w[3], [c for _r, c in w[4]]) for k, w in s.way.items() if w})
s.forget(3.0)
s.pen = True
T, V, (En, P) = s.maps(S, 0, 7)
_T, _V, (E8, _P) = s.maps(S, 0, 8)
check('1. ...its own copper costs a net nothing, whatever a party weighs by now: no price below nought, another net\'s as it stands',
      min(T.min(), V.min(), En.min(), P.min()) >= 0 and not En.any() and E8.max() >= 3.0, (float(En.min()), float(V.min()), float(E8.max())))
hung = s.hang(one[0])
s.off(one[0])
for h in hung:
    s.off(h)
check('1. ...and who is put off takes along whoever hangs on it, nothing of theirs left standing', len(hung) == 2 and not S.Ct.any() and not S.Cv.any() and not S.of_net[7],
      (hung, int(S.Ct.sum())))
# ...two parts whose lattices lie over each other, a pin of one net on each: B's one place a hole's keep off A's via
hole = [(a, b) for a in range(-3, 4) for b in range(-3, 4) if a * a + b * b < 10]
got = {}
for net_b in (7, 8):
    A_, B_ = (side(nm, 9, 9, ['P', 'Q'], x0=x0, places=ps, vv=hole, tv=([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)],) * 2, step=0.1)
              for nm, x0, ps in (('A', 0.0, [at(4, 4)]), ('B', 2.0, [at(3, 5), at(7, 4)])))
    for S1, S2, x0 in ((A_, B_, 2.0), (B_, A_, 0.0)):
        S1.lie_over(S2, (1.0, 1.5, 1.5, 3.2), [x0 + i for i in range(9)], [float(j) for j in range(9)])
    for S1, nm, c, ps, net_ in ((A_, 'a', at(4, 2), [at(4, 4)], 7), (B_, 'b', at(4, 6), [at(3, 5), at(7, 4)], net_b)):
        w = np.zeros(S1.n, bool)
        w[ps] = True
        S1.joins, S1.agents = True, [OS.Agent(nm, net_, S1, [], start=[(c, 0.0, [], [])], walk=w, serves=(nm,))]
    s = OS.Search([A_, B_], [], {}, [], log=lambda *a, **k: None)
    got[net_b] = (s.rounds() or s.turns(lim=200), s.way['b'] and (s.way['b'][2], s.way['b'][3]))
check('1. a pin of the neighbouring part, its lattice over this one: its copper is not ended on from here, and its via\'s hole keeps off one of its own net too',
      got == {7: (True, (at(7, 4), None)), 8: (True, (at(7, 4), None))}, got)
S, s, ok = pins(True, [at(2, 1), at(2, 5)], {'a': [at(4, 3)], 'b': [at(4, 5)]}, {'a': 7, 'b': 7})
before = sorted((w[2] is None) for w in s.way.values())
s.apart()
got = sorted(w[2] for w in s.way.values() if w[2] is not None)
S, s, _ok = pins(True, [at(2, 4)], two, {'a': 7, 'b': 7})
s.apart()
check('1. a pin that hangs on another gets a via of its own in the end where one stands in nobody\'s way, and hangs on where none does',
      ok and before == [False, True] and got == [at(2, 1), at(2, 5)] and sum(w[2] is None for w in s.way.values()) == 1, (before, got))
# ...no farther from the via than a via is worth, the whole way: a row of pins 0.4 of one apart, a place at one end and one beyond the last
row = {k: [at(1 + i, 1)] for i, k in enumerate('abcdefg')}
got = {}
for step_, ps in ((0.1, [at(1, 2), at(7, 2)]), (0.4, [at(1, 2), at(7, 2)]), (0.4, [at(1, 2)])):
    hole = [(a, b) for a in range(-3, 4) for b in range(-3, 4) if a * a + b * b < 10]
    S = side('J', 9, 9, ['P', 'Q'], places=ps, vv=hole, tv=(box, box), step=step_)
    S.joins, S.agents = True, []
    for k, cs in row.items():
        w = np.zeros(S.n, bool)
        w[ps] = True
        S.agents.append(OS.Agent(k, 7, S, [], start=[(cs[0], 0.0, [], [])], walk=w, serves=(k,)))
    s = OS.Search([S], [], {}, [], log=lambda *a, **k: None)
    s.rounds() or s.turns(lim=300)
    far = {k: round(s.rest(k, w[4][0][1]), 3) for k, w in s.way.items() if w is not None and w[3] is not None}
    got[step_, len(ps)] = (max(far.values()), len({w[2] for w in s.way.values() if w and w[2] is not None}), sum(s.way.get(k) is None for k in row))
check('1. ...and hangs no farther from a via, along the whole chain, than one is worth: one via for the row where its steps are cheap, two where they are dear',
      got[0.1, 2][1:] == (1, 0) and 0.5 < got[0.1, 2][0] <= 1.0 and got[0.4, 2][0] <= 1.0 and got[0.4, 2][1] == 2, got)
check('1. ...and with no place for a second via the pins too far wait: they do not call the first one theirs', got[0.4, 1][0] <= 1.0 and got[0.4, 1][1] == 1 and got[0.4, 1][2] > 0, got[0.4, 1])
S, s, ok = pins(True, [at(7, 4)], {'a': [at(2, 4), at(3, 4), at(4, 4)]}, {'a': 7})
w = s.way['a']
check('2. a pin starts at either end of its pad: only the track beyond the pad is paid', ok and abs(w[0] - (1.0 + 3 * 0.1)) < 1e-9 and [c for _r, c in w[1]] == [at(i, 4) for i in (4, 5, 6, 7)], (w[0], w[1]))



def chooses(a_ways):
    """two pins, each a choice of whole ways: `a` of a_ways, `b` of its one"""
    S = side('J', 9, 9, ['P', 'Q'], vv=[(0, 0)], step=0.1)
    ways = {n: [(1.0 + 0.1 * abs(i - 4), tuple((0, at(k, c)) for k in range(min(i, 4), max(i, 4) + 1)), at(i, c), None) for i in at_] for n, c, at_ in (('a', 2, a_ways), ('b', 6, [3]))}
    S.agents = [OS.Agent(n, net, S, ways[n], serves=(n,)) for n, net in (('a', 7), ('b', 8))]
    return OS.Search([S], [], {}, [], log=lambda *a, **k: None)


s = chooses([3, 6])
ok = s.rounds() or s.turns(lim=50)
first = {k: w[2] for k, w in s.way.items()}
s2 = chooses([6])
s2.better = lambda only=None: None                  # (what makes lanes cheaper: there is none here)
ok2 = s2.go_on(s.handed_on())
check('3. a way no longer among a party\'s own is laid again, the others kept', ok and ok2 and first == {'a': at(3, 2), 'b': at(3, 6)}
      and {k: w[2] for k, w in s2.way.items()} == {'a': at(6, 2), 'b': at(3, 6)}, (first, {k: w and w[2] for k, w in s2.way.items()}))

rng = np.random.default_rng(622)
point = lambda: tuple(rng.uniform(0, 40, 2).tolist())           # noqa: E731


def track(n):
    """a line of n pieces from anywhere, each a millimetre or two"""
    pts = [point()]
    for d in rng.uniform(-1.5, 1.5, (n, 2)).tolist():
        pts.append((pts[-1][0] + d[0], pts[-1][1] + d[1]))
    return list(zip(pts, pts[1:]))


s.bar, s.lines['F'] = 0.2, {f'p{i}': (i, track(3)) for i in range(400)}
wrong, asked, all_, met = [], 0, 0, 0
for i in range(300):
    if i % 3 == 0:          # (one laid anew, one taken off, one laid again elsewhere by as many pieces)
        s.lines['F'][f'q{i}'] = (1000 + i, track(1 + i % 4))
        s.lines['F'].pop(f'p{i}', None)
        s.lines['F'][f'p{i + 1}'] = (i + 1, track(3))
    mine = track(1 + i % 2)
    near = s.lines_near('F', mine)
    of_all = [o for o, (n, ls) in s.lines['F'].items() if any(OS.seg_near(*u, *v, s.bar) for u in mine for v in ls)]
    of_near = [o for o, n, ls in near if n == s.lines['F'][o][0] and any(OS.seg_near(*u, *v, s.bar) for u in mine for v in ls)]
    wrong += [(i, of_all, of_near)] if of_all != of_near else []
    asked, all_, met = asked + sum(len(ls) for _o, _n, ls in near), all_ + sum(len(ls) for _n, ls in s.lines['F'].values()), met + len(of_all)
check(f'4. {met} met in 300 askings, the same by all {all_} lines and by the {asked} near', not wrong and met > 50 and asked < all_ / 50, (wrong[:2], met, asked, all_))
check('4. ...and by none where nobody stands', s.lines_near('nowhere', track(2)) == [] and s.lines_near('F', []) == [])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
