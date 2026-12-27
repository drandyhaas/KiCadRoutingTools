#!/usr/bin/env python3
"""A byte on one layer, in the search for a group's ends (awx/one_layer.py).

  python3 tests/test_622_one_layer.py

1. how many tracks of a byte are not on its layer, the one most of them have: a pair is two, one that changes its layer on the way is on none;
2. what such a track costs: the time of two vias that nobody can tell, as a lane's own way costs it;
3. the bytes are match_lengths' own, the groups that a strobe reads, and none is asked for where the lanes have fewer than three layers, solid ground left out;
4. in the choice of a way: a lane goes to its fellows' layer for two vias where being off it costs more, and stays where it costs less; it is held there by the dearer price while the
   places are looked for; a way costs in the end what it was asked for, under a part in front too; a lane of no byte is asked as ever;
   A plane's layer is no byte's: a lane is not led there by its fellows, and pays there as anywhere off its byte's layer, also where nobody of the byte has a layer yet;
5. in the whole: each track off its byte's layer counts once, of a byte half on one layer and half on another too;
6. a whole field: five lanes come to one layer that without the price lie on two; one that has no way on that layer goes elsewhere, and a byte that no layer can hold lies on two, and nobody
   is left without a way;
7. what all of a byte would cost on each layer: a lane that has no way there counts as off it; asking moves nothing;
8. the step says of each byte, on the board it hands on, which layer it took, how many of its tracks run there and what the others would have cost; without a byte nothing.
"""
import json
import os
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import one_layer as OL  # noqa: E402
import one_matched as OM  # noqa: E402
import one_search as OS  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# ---- 1, 2
F, I, B = frozenset('F'), frozenset('I'), frozenset('B')
check('1. five tracks on one layer, a pair on another and one that changes: three off', (OL.main_layers([(F, 1)] * 5 + [(I, 2), (F | I, 1)]), OL.tracks_off([(F, 1)] * 5 + [(I, 2), (F | I, 1)])) == (({'F'}, 5), 3))
check('1. half and half: either layer is its own, and the other half is off', OL.main_layers([(F, 2), (I, 1), (I, 1)]) == ({'F', 'I'}, 2) and OL.tracks_off([(F, 2), (I, 1), (I, 1)]) == 2)
check('1. nobody laid, nobody off', OL.main_layers([]) == (set(), 0) and OL.tracks_off([]) == 0)
its = [(I, 1)] * 6 + [(F, 2), (B, 1)]
check('1. six on a plane\'s layer: the byte\'s is the one that most of the others have, and the six are off', (OL.main_layers(its, 'IG'), OL.tracks_off(its, 'IG')) == (({'F'}, 2), 7), OL.main_layers(its, 'IG'))
check('2. forty ps of the fastest layer, at half a via a mm', abs(OL.price_of(types.SimpleNamespace(fast=5.0), 0.5) - 4.0) < 1e-9)

# ---- 3
import match_lengths as ML  # noqa: E402

pad = lambda ref: types.SimpleNamespace(component_ref=ref)         # noqa: E731
group = lambda by, nets: types.SimpleNamespace(by=by, ends={n: (pad('C'), pad('M')) for n in nets})         # noqa: E731
was, ML.dram_groups = ML.dram_groups, lambda pcb, board: [[group('strobe', (1, 2, 3)), group('clock', (4, 5))]]
bus = lambda layers: types.SimpleNamespace(A=types.SimpleNamespace(ref='C'), pcb=None, layers=layers, legs=['a', 'b', 'c', 'x', 'y'], nid=dict(zip('abcxy', range(1, 6))),              # noqa: E731
                                           dst_of={l: types.SimpleNamespace(ref='M') for l in 'abcxy'})
got = OL.bytes_of(bus('FIB')), OL.bytes_of(bus('FGIB'), ('G',)), OL.bytes_of(bus('FGB'), ('G',)), OL.bytes_of(bus('FB')), OM.groups_of(bus('FB'))
ML.dram_groups = was
check('3. a byte is asked for on three layers, solid ground left out, and on no two; an address never', got[:4] == ([['a', 'b', 'c']], [['a', 'b', 'c']], [], []), got)
check('3. ...and all are drawn out to one another as before', got[4] == [['a', 'b', 'c'], ['x', 'y']], got[4])


# ---- 4
def lattice(name, ni, nj, x0, shut=()):
    """a lattice of 0.2 mm steps, a tenth of a via each, the pads on F, and I and B beneath; the lanes in `shut` have no place for a via"""
    n = ni * nj
    go = np.full((4, 3, ni, nj), OS.SHUT)
    for k in range(len(OS.WAYS)):
        go[k, :, 1:ni - 1, 1:nj - 1] = 0.1
    one = [[((0, 0),)]]
    edge = [(ni - 1 if x0 == 0 else 0) * nj + j for j in range(1, nj - 1)]
    return OS.Side(name, ni, nj, lambda c: (x0 + 0.2 * (c // nj), 0.2 * (c % nj)), ['F', 'I', 'B'], ['F', 'I', 'B'], go, edge, np.zeros(n, np.int64), one * 3, one * 3, one[0],
                   lambda net, ok=np.ones(n, bool): ok if net not in shut else ~ok)


def field(names, front=None, shut=(), pairs=()):
    """the lanes `names` from one lattice to the other, 2 mm of each its own, 10 mm between; `front` {layer: what a place there costs}"""
    nj = 4 + 3 * len(names)
    A, Z = lattice('A', 6, nj, 0.0, shut), lattice('Z', 6, nj, 11.0, shut)
    run = np.abs(np.arange(float(len(A.edge)))[:, None] - np.arange(float(len(Z.edge)))[None]) * 0.1 + 5.0
    dear = {L: np.full(len(A.edge), (front or {}).get(L, 0.0)) for L in 'FIB'}
    g = OS.Gap(A, Z, dict.fromkeys('FIB', run), lambda _lane: (dear, {L: np.zeros(len(Z.edge)) for L in 'FIB'}), np.arange(float(len(A.edge))), {L: np.arange(float(len(Z.edge))) for L in 'FIB'},
               later=lambda *_a: 0.0)
    start = lambda s, i, j: [(i * s.nj + j, 0.0, [], [])]          # noqa: E731
    lanes = [OS.Lane(k, n + 1, [(A, start(A, 2, 3 + 3 * n), np.zeros(A.n)), (Z, start(Z, 3, 3 + 3 * n), np.zeros(Z.n))], n + 1) for n, k in enumerate(names)]
    return OS.Search([A, Z], lanes, {L.key: g for L in lanes}, [L.key for L in lanes], log=lambda *_a, **_k: None)


def asked(price, on, seeking=False, held=14.0, planes=(), front=None):
    """lane a, its fellows on the layers `on`, of which `planes` are planes', a place in `front` costing it so much: (its way's layer, what it was asked for it, what it costs it then)"""
    Q = field(['a'], front)
    Q.set_bytes([('a', *on)] if on else (), price, held, planes)
    Q.on_of.update({k: frozenset(L) for k, L in on.items()})
    Q.lanes.update({k: types.SimpleNamespace(legs=1) for k in on})
    Q.seeking, Q.pen, Q.cu, Q.off_grid = seeking, True, {}, {}
    w = Q.ask('a')
    Q.set_('a', w)
    return w[1], w[0], Q.own('a')


fellows = {'b': 'I', 'c': 'I', 'd': 'F'}
alone, near, far = asked(3.4, {}), asked(3.4, fellows), asked(1.0, fellows)
check('4. alone it runs on its pads\' layer; to its fellows\' it goes for two vias where being off it costs 3.4', (alone[0], near[0]) == (('F', 'F'), ('I', 'I')) and abs(near[1] - alone[1] - 2) < 1e-6, (alone, near))
check('4. where being off it costs one it stays, and pays that', far[0] == ('F', 'F') and abs(far[1] - alone[1] - 1) < 1e-6, far)
check('4. it is held there while the places are looked for, whatever it costs after', asked(1.0, fellows, True)[0] == ('I', 'I') and asked(1.0, fellows, True, held=1.5)[0] == ('F', 'F'))
check('4. a way costs what it was asked for', all(abs(x - y) < 1e-6 for _w, x, y in (alone, near, far)), (alone, near, far))
check('4. half of them here and half there: it is at home with either', asked(3.4, {'b': 'I', 'c': 'F'})[:2] == alone[:2])
near, far = asked(3.4, fellows, planes='I'), asked(3.4, fellows, True, planes='IB', front={'F': 9.0})
check('4. most of them on a plane\'s layer: it is not led there, and stays with the one that is not, whatever that costs, while the places are looked for', (near[0], near[1]) == (alone[0], alone[1])
      and far[0] == ('F', 'F') and asked(0.0, fellows, front={'F': 9.0})[0] == ('I', 'I'), (near, far))
near, far = (asked(3.4, {'b': 'I', 'c': 'I'}, planes='I', front={'F': front}) for front in (4.0, 9.0))
check('4. all on a plane\'s: each pays for it there, and it is at home on any other', near[0] == ('B', 'B') and far[0] == ('B', 'B') and abs(near[1] - alone[1] - 2) < 1e-6 and abs(near[1] - near[2]) < 1e-6, (near, far))


def under(price, on):
    """lane a to a part behind another, and no way but under that one"""
    nj = 12
    A, C, Z = lattice('A', 6, nj, 0.0), lattice('C', 6, nj, 5.0), lattice('Z', 6, nj, 11.0)
    pt, rows = lambda s, cs: [s.xy(int(c)) for c in cs], list(range(1, 11))             # noqa: E731
    out, Z.edge = [5 * nj + j for j in rows], np.array(rows)
    link = np.where(np.eye(10) > 0, 2.5, OS.SHUT)
    way = types.SimpleNamespace(way=lambda _L, a, b, _second=False: np.array([A.xy(A.edge[a]), C.xy(rows[b])], float), ask=lambda *_a: (0.0, None))
    t = OS.Through(C, rows, np.arange(10.0), dict.fromkeys('FIB', np.full((len(A.edge), 10), 2.0)), out, dict.fromkeys('FIB', link), line=lambda o, b, _L: pt(C, out[o:o + 1]) + pt(Z, rows[b:b + 1]),
                   passing=way)
    g = OS.Gap(A, Z, {L: np.full((len(A.edge), 10), OS.SHUT) for L in 'FIB'}, lambda _lane: ({L: np.zeros(len(A.edge)) for L in 'FIB'}, {L: np.zeros(10) for L in 'FIB'}),
               np.arange(float(len(A.edge))), {L: np.arange(10.0) for L in 'FIB'}, thru=[t])
    Q = OS.Search([A, Z, C], [OS.Lane('a', 1, [(A, [(2 * nj + 2, 0.0, [], [])], np.zeros(A.n)), (Z, [(3 * nj + 2, 0.0, [], [])], np.zeros(Z.n))], 1)], {'a': g}, ['a'], log=lambda *_a, **_k: None)
    Q.set_bytes([('a', *on)], price, 14.0)
    Q.on_of.update({k: frozenset(L) for k, L in on.items()})
    Q.lanes.update({k: types.SimpleNamespace(legs=1) for k in on})
    Q.pen, Q.cu, Q.off_grid = True, {}, {}
    w = Q.ask('a')
    Q.set_('a', w)
    return w[5]['thru'] is not None, w[1], w[0], Q.own('a')


near, far = under(3.4, fellows), under(1.0, fellows)
check('4. under a part in front the same', near[:2] == (True, ('I', 'I')) and far[:2] == (True, ('F', 'F')) and all(abs(q[2] - q[3]) < 1e-6 for q in (near, far)), (near, far))

# ---- 5
Q = field('abcd')
Q.pen, Q.cu, Q.off_grid = True, {}, {}
for k, L in zip('abcd', 'FFII'):
    Q.gap_of[k].front = lambda _lane, L=L: ({M: np.full(len(Q.gap_of['a'].A.edge), 0.0 if M == L else 50.0) for M in 'FIB'}, {M: np.zeros(len(Q.gap_of['a'].B.edge)) for M in 'FIB'})
    Q.set_(k, Q.ask(k))
plain = Q.total()
Q.set_bytes([tuple('abcd')], 3.4, 14.0)
Q.on_of.update({k: frozenset(L) for k, L in zip('abcd', 'FFII')})
half = Q.total()
Q.on_of['d'] = frozenset('F')
check('5. half and half two tracks are off, and count once each', abs(half - plain - 2 * 3.4) < 1e-6, half - plain)


# ---- 6
def whole(price, only=(), never=()):
    """five lanes, of which three find layer I cheaper by themselves and two F; `only`: those that have no place for a via, and F alone; `never`: those that have no place on F"""
    names = 'abcde'
    Q = field(names, shut={names.index(k) + 1 for k in only})
    g = Q.gap_of['a']
    cost = {k: {'F': OS.SHUT if k in never else 3.0 if k in 'abc' else 0.0, 'I': 0.0, 'B': 4.0} for k in names}
    g.front = lambda lane: ({L: np.full(len(g.A.edge), cost[lane.key][L]) for L in 'FIB'}, {L: np.zeros(len(g.B.edge)) for L in 'FIB'})
    if price:
        Q.set_bytes([tuple(names)], price, 14.0)
    return Q.run(), ''.join(Q.way[k][1][0] for k in names), Q


(ok0, on0, _Q), (ok1, on1, _Q1), (ok2, on2, Q) = whole(0.0), whole(3.4), whole(3.4, only='e')
check('6. without the price three on one layer and two on another; with it all five on one', (ok0, on0, ok1, on1) == (True, 'IIIFF', True, 'IIIII'), (ok0, on0, ok1, on1))
check('6. one that has no way there goes where it can, and nobody waits', (ok2, on2) == (True, 'IIIIF') and not Q.seeking, (ok2, on2))
ok3, on3, _Q3 = whole(3.4, only='ace', never='bd')
check('6. a byte that no layer can hold: each where it can, and nobody waits', (ok3, on3) == (True, 'FIFIF'), (ok3, on3))
ok3, on3, _Q3 = whole(3.4, only='ace')
check('6. where the most of them cannot leave their pads\' layer the others come to them, and nobody waits', (ok3, on3) == (True, 'FFFFF'), (ok3, on3))

# ---- 7
was, total = dict(Q.way), Q.total()
said, again = Q.bytes_said(), Q.bytes_said()
(b, layer, cost), = said
# (a way costs 5.6 on the pads' layer and two vias more on another; a, b and c pay 3 for their places on F, all pay 4 on B; e has no other layer than F)
want = {'F': 3 * 8.6 + 2 * 5.6, 'I': 4 * 7.6 + 5.6 + 3.4, 'B': 3 * (7.6 + 3.4) + 2 * (5.6 + 3.4)}
check('7. its layer, and on each what all lanes would pay there, or off it where that is less or there is no way; the cheapest first', b == tuple('abcde') and layer == 'I' and list(cost) == ['F', 'I', 'B']
      and all(abs(cost[L] - want[L]) < 1e-3 for L in want), (said, want))
check('7. asked twice the same, and nothing has moved', said == again and all(Q.way[k] is was[k] for k in was) and abs(Q.total() - total) < 1e-9)
Q.planes = frozenset('B')
check('7. what it would cost on a plane\'s layer is not told: none may be there', list(Q.bytes_said()[0][2]) == ['F', 'I'], Q.bytes_said())

# ---- 8
import test_memory_report as TM  # noqa: E402

with tempfile.TemporaryDirectory(prefix='one_layer_') as td:
    out = TM.board(td, 'out', {'DDR_DQ1': TM.FRONT, 'DDR_DQ2': [('F.Cu', 1.0), ('B.Cu', 14.0), ('F.Cu', 15.0)]}, byte=TM.BACK, orders=TM.BACK)
    os.mkdir(os.path.join(td, 'group'))
    for name, more in (('with', {'bytes': [{'nets': TM.BYTE, 'cost': {'In2.Cu': 20.0, 'In1.Cu': 21.5, 'B.Cu': 23.25, 'F.Cu': 31.0}}]}), ('none', {})):
        with open(os.path.join(td, 'group', 'group.json'), 'w', encoding='utf-8') as f:
            json.dump({'buses': {}, **more}, f)
        with open(os.path.join(td, 'lay.summary.json'), 'w', encoding='utf-8') as f:
            json.dump({'field': os.path.join(td, 'group', 'shared_field.kicad_pcb')}, f)
        said = []
        got = OL.on_board(out, [None, os.path.join(td, 'lay.summary.json'), os.path.join(td, 'no.json')], said.append)
        if name == 'none':
            check('8. a step whose groups say nothing of a byte says nothing', (got, said) == ([], []), (got, said))
        else:
            check('8. of the byte on the board: its layer, how many run there, where the others do, and what each layer would have cost', len(got) == 1 and {**got[0], 'name': ''} == {
                'name': '', 'layer': 'B.Cu', 'on': 6, 'tracks': 8, 'layers': {'B.Cu': 6, 'F.Cu': 1, 'B.Cu > F.Cu': 1}, 'cost': {'In2.Cu': 20.0, 'In1.Cu': 21.5, 'B.Cu': 23.25, 'F.Cu': 31.0}}, got)
            check('8. ...in a line: the cheapest, the next and the one it has', said == ['route_bus: byte_lane_0, U1 to U2: 6 of 8 tracks on B.Cu, 1 on F.Cu, 1 on B.Cu > F.Cu; the whole byte would cost least on In2.Cu, 1.5 vias more on In1.Cu, '
                                              '3.2 vias more on B.Cu'], said)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
