#!/usr/bin/env python3
"""A line a source shares with two chips: a lane from the source to the one, and one from there to the other, in one queue of the one search (one_search.Search.shared).

  python3 tests/test_622_lines_chip_to_chip.py

1. at the ball the two have in common they stand on ONE via, whichever is laid first, and it is paid once; a lane of another net keeps off it;
2. on one layer they need none there; inside the part neither's copper is in the other's way, but they leave it at two places as two nets do, and between the parts they cross like any;
3. put on the arrays they may stand on the same points; two lanes of two lines may not (lattice_ends.put, audit);
4. the second lane of a net has a name of its own in the queue (lattice_ends.lane_names, called), and a group's source is told where a bus of it begins at another's chip (group_ends.source_of);
5. drawn, what both stand on is there once (lattice_group.drawn_once);
6. the field says whose each piece is, by its uuid, and what both lanes stand on is locked there, until the merge (lattice_group.told_whose, group_ends.whose, lock); a bus's vias
   and millimetres are counted by it (whole_route.grade_counts);
7. ON THE ONE BUS'S BOARD THE OTHER'S LANE IS A STRANGER (joint_lanes.foreign): what it publishes and what is its alone on the field stand there as a net of their own, with no pad and
   no lane, so that every stage plans round them; a pair's two legs stay a pair; a bus publishes its own lane's copper alone;
8. MERGED each bus gives what it laid and its own lane's end as it left it, the first of them what both stand on, once and free again (negotiated_buses.merge); a net one bus
   alone lays comes as it always did. Of a line on through three chips the via at each ball comes from a bus that stands on it, whichever bus is first.
"""
import contextlib
import io
import itertools
import json
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import group_ends  # noqa: E402
import lattice_ends as FL  # noqa: E402
import lattice_group as LG  # noqa: E402
import one_search as OS  # noqa: E402
from book_by_hand import stand  # noqa: E402

BAD, NCHK = [], [0]
NEAR = [(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1)]
LAYERS = ('F', 'B', 'C')


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def side(name, x0, y0, ni=12, nj=12, h=0.4):
    n, nl = ni * nj, len(LAYERS)
    go = np.full((4, nl, ni, nj), OS.SHUT)
    go[:, :, 1:-1, 1:-1] = 0.05
    ok = np.array([0 < c // nj < ni - 1 and 0 < c % nj < nj - 1 for c in range(n)])
    edge = [i * nj + j for i in range(ni) for j in range(nj) if i in (0, ni - 1) or j in (0, nj - 1)]
    return OS.Side(name, ni, nj, lambda c: (x0 + h * (c // nj), y0 + h * (c % nj)), LAYERS, LAYERS, go, edge, np.zeros(n, np.int32),
                   [[list(NEAR)]] * nl, [[list(NEAR)]] * nl, [list(NEAR)], lambda net: ok)


class Straight:
    """one_sides.Passing's way and ask, straight from edge point to edge point"""

    def __init__(self, A, B):
        self.p, self.q = [A.xy(int(c)) for c in A.edge], [B.xy(int(c)) for c in B.edge]
        self.at = tuple([s.xy(min(max(c // s.nj, 1), s.ni - 2) * s.nj + min(max(c % s.nj, 1), s.nj - 2)) for c in s.edge.tolist()] for s in (A, B))

    def way(self, L, a, b, round_=False):
        return np.array([self.p[a], self.q[b]], float)

    def inside(self, a, b):
        return tuple(np.array([v[i]], float) for v, i in zip(self.at, (a, b)))

    def ask(self, L, a, b, asks=None, own=(None, True), second=None):
        return (asks((), {}, (L, self.way(L, a, b), own, None, self.inside(a, b))) if asks else 0.0), None


BALL = {'S': (6, 6), 'M': (5, 5), 'N': (6, 6)}


def queue(lanes, order=None, n_at=(9.0, 9.0)):
    """a source S and two chips M and N, M east of it and N south of M (or at `n_at`); `lanes` {key: (net, from, to, its layers, {part: its ball, where not BALL's})}, each its own bus"""
    S = {'S': side('S', 0.0, 0.0), 'M': side('M', 9.0, 0.0), 'N': side('N', *n_at)}
    made, gaps = [], {}
    for bus, (key, (net, a, b, on, balls)) in enumerate(lanes.items()):
        A, B = S[a], S[b]
        d = Straight(A, B)
        run = np.array([[0.05 * float(np.hypot(p[0] - q[0], p[1] - q[1])) for q in d.q] for p in d.p])
        front = lambda lane, A=A, B=B, on=on: [{L: np.zeros(len(s.edge)) + (0.0 if L in on else OS.SHUT) for L in LAYERS} for s in (A, B)]     # noqa: E731
        order_ = [np.arange(len(A.edge), dtype=float), {L: np.arange(len(B.edge), dtype=float) for L in LAYERS}]
        g = OS.Gap(A, B, {L: run for L in LAYERS}, front, *order_, dive=(2.0, 1.0, 12.0), short=False, passing=d, bus=bus, free=lambda lane, flat, n=run.shape: np.ones(n, bool))
        at = lambda s: s.nj * balls.get(s.name, BALL[s.name])[0] + balls.get(s.name, BALL[s.name])[1]         # noqa: E731, B023
        made.append(OS.Lane(key, net, [(s, [(at(s), 0.0, [], [])], np.zeros(s.n)) for s in (A, B)], 1 + bus))
        gaps[key] = g
    return OS.Search(list(S.values()), made, gaps, order or list(lanes), log=lambda *a, **k: None, inside=True), S


# ---- 1
got = {}
for order in (('n', 'M-N:n'), ('M-N:n', 'n')):
    Q, S = queue({'n': (1, 'S', 'M', ('B',), {}), 'M-N:n': (1, 'M', 'N', ('C',), {})}, order)
    ok = Q.run()
    at = [Q.way['n'][2][1][1], Q.way['M-N:n'][2][0][1]]
    vias = sum(v is not None for w in Q.way.values() for _p, v in w[2])
    legs = sum(Q.own(k) for k in Q.lanes)
    alone = []
    for k, its in (('n', (1, 'S', 'M', ('B',), {})), ('M-N:n', (1, 'M', 'N', ('C',), {}))):
        q, _s = queue({k: its})
        q.run()
        alone.append(q.own(k))
    got[order] = ok, at[0] == at[1] is not None, vias, 0.5 < sum(alone) - legs <= 1.0          # (a via's price, less a step or two to it)
check('1. a line\'s two lanes stand on one via at the ball they share, whichever comes first, and it is paid once', set(got.values()) == {(True, True, 4, True)}, got)
Q, S = queue({'n': (1, 'S', 'M', ('B',), {}), 'M-N:n': (1, 'M', 'N', ('C',), {}), 'x': (2, 'S', 'M', ('B',), {'S': (6, 9), 'M': (5, 7)})})
ok = Q.run()
v, x = Q.way['n'][2][1][1], Q.way['x'][2][1][1]
s = S['M']
check('1. ...a lane of another net keeps off it', ok and Q.way['M-N:n'][2][0][1] == v and max(abs(v // s.nj - x // s.nj), abs(v % s.nj - x % s.nj)) > 1, (ok, divmod(v, s.nj), divmod(x, s.nj)))
Q.pen = True
two = set(Q.stands_at(s, v, 1)), Q.stands_at(s, v, 2), [k for k in Q.lanes if Q.pays_via(k, s, v, 1)]
check('1. ...both are said to stand there, one pays', two[0] == {'n', 'M-N:n'} and two[1] == [] and len(set(two[2]) & {'n', 'M-N:n'}) == 1, two)

# ---- 2
Q, S = queue({'n': (1, 'S', 'M', ('F',), {}), 'M-N:n': (1, 'M', 'N', ('F',), {})})
ok = Q.run()
ways = [Q.way[k] for k in Q.lanes]
check('2. on one layer they need no via at the ball, and neither is in the other\'s way', ok and all(v is None for w in ways for _p, v in w[2]) and all(Q.in_way(k, Q.way[k]) == set() for k in Q.lanes), ok)
w = Q.way['n']
(L, pts), = Q.between('n', w)
stand(Q, 'M-N:n', Q.nets('M-N:n'), ways=[('F', [pts[0] - (0.0, 2.0), pts[-1] + (0.0, 2.0)])], lane=True)
got = [j for j, _two in Q.met('n', 'F', np.array([[1.0, 9.0], [12.0, -9.0]]), Q.leave('n'), (False, False))]
check('2. ...where their ways meet they cross as two lines do', got == ['M-N:n'], got)
apart = {}
for nets in ((1, 1), (1, 2)):       # (both ways lead west from the one ball; of two nets each has its own, two rows apart)
    Q, S = queue({'n': (nets[0], 'S', 'M', ('F',), {}), 'M-N:n': (nets[1], 'M', 'N', ('F',), {'M': (5, 5) if nets[1] == 1 else (5, 7)})}, n_at=(0.0, 1.0))
    ok, s = Q.run(), S['M']
    a, b = (divmod(Q.way[k][2][e][0][-1][1], s.nj) for k, e in (('n', 1), ('M-N:n', 0)))
    apart[nets] = ok, a[0] == b[0] == 0, abs(a[1] - b[1])
check('2. ...and leaving on one side they do at two places, as two nets do', all(ok and west and d > 1 for ok, west, d in apart.values()), apart)


# ---- 3
class Lat:
    def put(self, *a):
        self.got = a

    def differs(self, *a):
        return 0


def array():
    return types.SimpleNamespace(occ={L: {} for L in 'FB'}, vias={}, routes={}, ver=0, lat=Lat(), pb={}, resv=types.SimpleNamespace(match={}), un0=set())


keep = FL.diag_shadow, FL.unserved
FL.diag_shadow, FL.unserved = lambda R, pts: [], lambda R: set()
said = {}
for what, lines in (('one line', ('n', 'n')), ('two lines', ('n', 'm')), ('no line', (None, None))):
    R = array()
    for leg, line, (L, q) in zip(('n', 'M-N:n'), lines, (('F', (3, 2)), ('B', (4, 3)))):
        FL.put(R, leg, {'pts': [('F', (2, 2)), ('F', (3, 3)), (L, (3, 3)), (L, q)], 'via': (3, 3), 'exit': (L, q), **({'line': line} if line else {})})
    said[what] = R.occ['F'][3, 3], R.vias[3, 3], len(R.routes)
    said[what] += (FL.audit(R),)
FL.diag_shadow, FL.unserved = keep
check('3. on the arrays what the first of a line stands on stays its own, and the audit finds nothing; two lines there are found', said['one line'] == ('n', 'n', 2, [])
      and said['two lines'][3] and said['no line'][3], said)

# ---- 4
cap = lambda s, d, ns: {'st': dict(sref=s, dref=d, dests=[d], buses=[ns], **{k: {n: k for n in ns} for k in ('byname', 'launch', 'src_pad', 'dst_pad')}), 'env': {}}        # noqa: E731
caps = {'M': cap('S', 'M', ['a', 'b_P', 'b_N']), 'N': cap('S', 'N', ['c']), 'M-N': cap('M', 'N', ['a', 'b_P', 'b_N', 'c'])}
names = FL.lane_names(caps)
check('4. a net\'s second lane is called by its bus too, the first as the net', names == {('M', 'a'): 'a', ('M', 'b_P'): 'b_P', ('M', 'b_N'): 'b_N', ('N', 'c'): 'c', ('M-N', 'a'): 'M-N:a',
      ('M-N', 'b_P'): 'M-N:b_P', ('M-N', 'b_N'): 'M-N:b_N', ('M-N', 'c'): 'M-N:c'}, names)
as_is, new = FL.called(caps['M'], {'a': 'a'}), FL.called(caps['M-N'], {n: v for (b, n), v in names.items() if b == 'M-N'})
import pairs  # noqa: E402
check('4. ...a capture is read by those names, and a pair stays one', as_is is caps['M'] and list(new['st']['launch']) == ['M-N:a', 'M-N:b_P', 'M-N:b_N', 'M-N:c']
      and list(pairs.members(list(new['st']['launch']))[1].values()) == [('M-N:b_P', 'M-N:b_N')] and list(caps['M-N']['st']['launch']) == ['a', 'b_P', 'b_N', 'c'], new['st']['launch'])
told = {'M-N': dict(caps['M-N'], env={'GROUP_BUSES': json.dumps([['S', 'M'], ['S', 'N'], ['M', 'N']])}), 'N': caps['N']}
try:
    group_ends.source_of({'M-N': caps['M-N'], 'x': cap('T', 'U', ['z'])})
    two = 'taken'
except SystemExit as e:
    two = str(e)
check('4. ...the group\'s source is the one no bus of it ends at, or the one its first bus begins at', group_ends.source_of(caps) == 'S' and group_ends.source_of(told) == 'S' and 'one source' in two, two)

# ---- 5
T = lambda a, b, net, bus: {'start': (a, 0.0), 'end': (b, 0.0), 'layer': 'F', 'net_id': net, 'lane': (bus, 'n')}          # noqa: E731
its = [T(0.0, 1.0, 1, 'M'), T(1.0, 2.0, 1, 'M'), T(1.0, 0.0, 1, 'M-N'), T(1.0, -1.0, 1, 'M-N'), T(0.0, 1.0, 2, 'M'), T(0.0, 1.0, 2, 'M')]
via = [{'x': 1.0, 'y': 0.0, 'net_id': 1, 'lane': (b, 'n')} for b in ('M', 'M-N')]
tr, vs, whose = LG.drawn_once(its, via, {1})
check('5. what two lanes of a line both draw is there once, whichever way round, another net\'s left alone', tr == its[:2] + its[3:] and vs == via[:1], (tr, vs))
check('5. ...and whose each piece is, is told', sorted(sorted(v) for v in whose.values()) == [['M'], ['M', 'M-N'], ['M', 'M-N'], ['M-N']], whose)

# ---- 6
import tempfile  # noqa: E402
import awx_settings  # noqa: E402
import joint_lanes  # noqa: E402
import negotiated_buses as NB  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
tmp = tempfile.TemporaryDirectory()
u = lambda name: f'00000000-0000-0000-0000-{name.encode().hex():0>12}'            # noqa: E731
seg = lambda name, a, b, L='F.Cu', net=1: f'\t(segment\n\t\t(start {a[0]} {a[1]})\n\t\t(end {b[0]} {b[1]})\n\t\t(width 0.1)\n\t\t(layer "{L}")\n\t\t(net {net})\n\t\t(uuid "{u(name)}")\n\t)\n'     # noqa: E731
via = lambda name, at, net=1: f'\t(via\n\t\t(at {at[0]} {at[1]})\n\t\t(size 0.4)\n\t\t(drill 0.2)\n\t\t(layers "F.Cu" "B.Cu")\n\t\t(net {net})\n\t\t(uuid "{u(name)}")\n\t)\n'          # noqa: E731
NETS = ('/A5', '/X', '/D_P', '/D_N')


def board(name, *items):
    path = os.path.join(tmp.name, name)
    with open(path, 'w') as f:
        f.write('(kicad_pcb\n\t(version 20240108)\n\t(generator "t")\n\t(general\n\t\t(thickness 1.6)\n\t)\n\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(31 "B.Cu" signal)\n\t\t(44 "Edge.Cuts" user)\n\t)\n'
                '\t(net 0 "")\n' + ''.join(f'\t(net {i + 1} "{n}")\n' for i, n in enumerate(NETS)) + ''.join(items) + ')\n')
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w') as f:
        f.write('{}')
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


# (at the ball (0, 0) both lanes share the stub to a via at (1, 0); one comes in to it from the west on B.Cu, the other goes on north on F.Cu)
STUB, VIA, IN_, ON, X_ = seg('stub', (0, 0), (1, 0)), via('via', (1, 0)), seg('in', (1, 0), (-3, 0), 'B.Cu'), seg('on', (1, 0), (1, 5)), seg('x', (8, 0), (9, 0), net=2)
group = os.path.join(tmp.name, 'group')
os.makedirs(group)
field = board('field.kicad_pcb', STUB, VIA, IN_, ON, X_)
as_drawn = open(field).read()
at = lambda *e, **k: LG.place(1, *e, **k)          # noqa: E731
told = LG.told_whose(field, {at((0, 0), (1, 0), layer='F.Cu'): ['M', 'M-N'], at((1, 0)): ['M', 'M-N'], at((-3, 0), (1, 0), layer='B.Cu'): ['M'], at((1, 0), (1, 5), layer='F.Cu'): ['M-N']}, {1: 'A5'})
check('6. the field says whose each piece is, by its uuid', told == {'A5': {u('stub'): ['M', 'M-N'], u('via'): ['M', 'M-N'], u('in'): ['M'], u('on'): ['M-N']}}, told)
near = [k * 5e-5 + d for k in range(1, 40000, 97) for d in (-3e-14, 0.0, 3e-14)]
check('6. ...a point half way between two places too: the same one as drawn and as the file has it', all(at((x, 0)) == at((float(f'{x:.6f}'), 0)) for x in near)
      and at((0.0001, 0)) != at((0.0002, 0)))
p = read(field)
locked = {o.uuid for o in (*p.segments, *p.vias) if o.locked}
check('6. ...what both lanes stand on is locked, and nothing else', locked == {u('stub'), u('via')} and len(p.segments) == 4 and len(p.vias) == 1, locked)
json.dump({'buses': {b: {'plan': {'nets': ns}} for b, ns in (('M', ['A5', 'X']), ('N', ['Z']), ('M-N', ['A5']))}, 'whose': told}, open(os.path.join(group, 'group.json'), 'w'))
w = {b: group_ends.whose(group, b) for b in ('M', 'M-N', 'N')}
check('6. ...and each bus reads it as its own', [(sorted(v.nets), sorted(v.mine), sorted(v.theirs), len(v.both)) for v in w.values()]
      == [(['A5'], [u('in')], [u('on')], 2), (['A5'], [u('on')], [u('in')], 2), ([], [], [], 0)], w)

import whole_route as WR  # noqa: E402
own = [WR.grade_counts(field, {'A5'}, group, b) for b in ('M', 'M-N')]
check('6. ...and a bus\'s vias and millimetres are its own lanes\', what both stand on counted for each', own == [('1', '5'), ('1', '6')] and WR.grade_counts(field, {'A5', 'X'}) == ('1', '11'), own)

check('6. ...and its lanes counted once, whether the lay left one open, was not given it, or laid it and it is laid again',
      [WR.lanes_laid(lays, 18) for lays in (('17/18', '1/1'), ('17/17', '1/1'), ('18/18', '1/1'), ('15/18', '2/3'))] == ['18/18', '18/18', '18/18', '17/18'])

# ---- 7
jd = os.path.join(tmp.name, 'jd')
os.makedirs(os.path.join(jd, 'lanes'))
json.dump({'bus': 'M-N', 'pieces': [[1, 5, 1, 9, 'F.Cu', 'A5']], 'vias': [[1, 9, 'A5']], 'bench': {'pieces': [[1, 0, 1, 5, 'F.Cu', 'A5', 0.1]], 'vias': []}}, open(os.path.join(jd, 'lanes', 'M-N.json'), 'w'))
json.dump({'bus': 'N', 'pieces': [[5, 5, 6, 5, 'F.Cu', 'X']], 'vias': []}, open(os.path.join(jd, 'lanes', 'N.json'), 'w'))
env = {'JOINT_DIR': jd, 'JOINT_BUS': 'M', 'JOINT_TURN': '0,0,0', 'JOINT_FOREIGN': 'all', 'JOINT_ORDER': 'M-N,N,M', 'GROUP_ENDS': group}
with awx_settings.given({**awx_settings.environ(), **env}):
    p = read(field)
    n = joint_lanes.foreign(p)
    mine = joint_lanes._bench_copper(field, {'A5'}, 0, 0.0, 0.0)
name = lambda o: p.nets[o.net_id].name            # noqa: E731
by = {o.uuid: name(o) for o in (*p.segments, *p.vias)}
new = sorted(name(o) for o in (*p.segments, *p.vias) if o.uuid.startswith('joint-'))
check('7. the other lane, as it is published and as the field has its end, is a net of its own with no pad; what is this bus\'s or both\'s stays',
      n == 4 and new == ['/X', 'A5~', 'A5~', 'A5~'] and by[u('on')] == 'A5~' and [by[u(k)] for k in ('in', 'stub', 'via', 'x')] == ['/A5'] * 3 + ['/X']
      and not next(v for v in p.nets.values() if v.name == 'A5~').pads, (n, new, by))
check('7. ...a pair\'s legs stay a pair, and no net of the board is called so', joint_lanes.strange({'D_P', 'D_N', 'A5'}, {'D_P', 'D_N', 'A5', 'X'}) == {'D_P': 'D~_P', 'D_N': 'D~_N', 'A5': 'A5~'}
      and joint_lanes.strange({'CS'}, {'CS', 'CS~'}) == {'CS': 'CS~~'})
check('7. ...and it publishes its own lane\'s end alone', [r_[4] for r_ in mine[0]] == ['B.Cu'] and mine[1] == [], mine)

# ---- 8
def summary(dest, src, nets):
    path = os.path.join(tmp.name, f'{src}-{dest}.json')
    json.dump({'src': src, 'dest': dest, 'routed': nets, 'refused': {}}, open(path, 'w'))
    return path


LOCKED = open(field).read()
body = LOCKED[LOCKED.index('\t(segment'):LOCKED.rstrip().rindex(')')]
first = board('m.kicad_pcb', body, seg('laid1', (-3, 0), (-9, 0), 'B.Cu'), seg('laidx', (9, 0), (9, 9), net=2))
# (the second bus has drawn its own end anew, a hair to the east, and its lane on from there; the first bus's copy still has it where the field did)
second = board('mn.kicad_pcb', body.replace(ON, ''), seg('on2', (1, 0), (1.1, 5)), seg('laid2', (1.1, 5), (1.1, 9)))
check('8. (the second bus\'s board holds no more the end the field gave it)', u('on') not in open(second).read() and u('on') in open(first).read())
got = {}
for order in ('first', 'second'):
    its = [(first, summary('M', 'S', ['A5', 'X'])), (second, summary('N', 'M', ['A5']))]
    out = os.path.join(tmp.name, order + '.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        bus_of = NB.merge(out, its if order == 'first' else its[::-1], 'S', log=lambda *a, **k: None, field=field, group=group)
    p = read(out)
    ids = [o.uuid for o in (*p.segments, *p.vias)]
    got[order] = sorted(ids) == sorted(map(u, ('stub', 'via', 'in', 'laid1', 'on2', 'laid2', 'x', 'laidx'))), any(o.locked for o in (*p.segments, *p.vias)), bus_of
check('8. merged: each bus\'s own lane and its end as that bus left it, what both stand on once and free again, whichever comes first',
      all(v[0] and not v[1] for v in got.values()) and got['first'][2] == {'A5': 'M', 'X': 'M'} and got['second'][2] == {'A5': 'M-N', 'X': 'M'}, got)
# (the line goes on from N to P: at N's ball, (1, 9), the second and the third bus stand on one via; the first is not there)
STUB2, VIA2, ON2 = seg('stub2', (1, 9), (2, 9)), via('via2', (2, 9)), seg('to3', (2, 9), (2, 12))
field = board('field3.kicad_pcb', STUB, VIA, IN_, ON, STUB2, VIA2, ON2)
told = LG.told_whose(field, {at((0, 0), (1, 0), layer='F.Cu'): ['M', 'M-N'], at((1, 0)): ['M', 'M-N'], at((-3, 0), (1, 0), layer='B.Cu'): ['M'], at((1, 0), (1, 5), layer='F.Cu'): ['M-N'],
                             at((1, 9), (2, 9), layer='F.Cu'): ['M-N', 'N-P'], at((2, 9)): ['M-N', 'N-P'], at((2, 9), (2, 12), layer='F.Cu'): ['N-P']}, {1: 'A5'})
json.dump({'buses': {b: {'plan': {'nets': ['A5']}} for b in ('M', 'M-N', 'N-P')}, 'whose': told}, open(os.path.join(group, 'group.json'), 'w'))
LOCKED = open(field).read()
body = LOCKED[LOCKED.index('\t(segment'):LOCKED.rstrip().rindex(')')]
three = [(board('l1.kicad_pcb', body, seg('laid1', (-3, 0), (-9, 0), 'B.Cu')), summary('M', 'S', ['A5'])), (board('l2.kicad_pcb', body, seg('laid2', (1, 5), (1, 9))), summary('N', 'M', ['A5'])),
         (board('l3.kicad_pcb', body, seg('laid3', (2, 12), (2, 20))), summary('P', 'N', ['A5']))]
got, called = {}, {u(k): k for k in ('stub', 'via', 'in', 'on', 'stub2', 'via2', 'to3', 'laid1', 'laid2', 'laid3')}
for order in itertools.permutations(range(3)):
    with contextlib.redirect_stdout(io.StringIO()):
        NB.merge(out, [three[k] for k in order], 'S', log=lambda *a, **k: None, field=field, group=group)
    p = read(out)
    got[order] = sorted(called[o.uuid] for o in (*p.segments, *p.vias)), any(o.locked for o in (*p.segments, *p.vias))
check('8. ...a line on through three chips: what two of its lanes stand on at a ball is there once, whichever bus comes first and though the first is not on it',
      all(v == (sorted(called.values()), False) for v in got.values()), got)
tmp.cleanup()

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
