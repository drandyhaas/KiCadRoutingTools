#!/usr/bin/env python3
"""A net that several others shut in is given the ground round its pads, all of them at once.

  python3 tests/test_the_ground_round_a_shut_in_pad.py

The router lifts one net at a time for another, and joins that one again. A pad that two of them run round has no way out so: with either gone the
other still stands there. One board shipped such a net open after four passes; with the tracks within 2 mm of its pads taken up, 15 nets cut
there, one pass of 12 seconds planned them all together and joined every one.

1. THE QUESTION (ways_on.ways_from): whose tracks round which pads go, where the net has its way without them; none where that gives it none: then
   the board stays as it is. Never what no pass moves (locked tracks, those of protected nets), nor a track that the board the chain began with has,
   nor one of another net that is open. A net that every pass left open though it has a way is given the ground too: none of them found that way.
2. IN THE CHAIN (autoroute.route_passes): the pass a finer size begins with goes on from the best board without them; so does one more when every other
   pass is done, and the very last, in which a differential pair gives way too. No pass runs twice from the same board, and each ships only with fewer
   nets open than the board it went on from.
3. ...and before any finer size the SECOND PASS, at the sizes of the first: of 29 boards with such a net open after the first it closes 12, where one that
   lifts a net at a time closed one. Where there is nothing to clear it is the second pass it was. With --finish the first pass goes on from a board with
   nets open as well, and begins so too.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402
import ways_on as WO  # noqa: E402

N, BAD = [0], []


def check(what, ok, got=''):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


# ---- 1
def ring(x, y, r, net, layer, locked=False):
    """tracks all round a place"""
    c = [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]
    return [(a, b, layer, net, locked) for a, b in zip(c, c[1:] + c[:1])]


NETS = ['', 'S', 'IN', 'OUT', 'WALL', 'PAIR', 'FAR', 'OPEN']
PADS = [('S', 5, 10), ('S', 15, 10), ('IN', 2, 2), ('IN', 2, 4), ('OUT', 4, 2), ('OUT', 4, 4), ('WALL', 6, 2), ('WALL', 6, 4), ('PAIR', 8, 2), ('PAIR', 8, 4), ('FAR', 18, 2), ('FAR', 18, 18), ('OPEN', 10, 2), ('OPEN', 10, 4)]
# (S1 in two rings on the front, one within the other, and in locked ones on the back: with one of the two gone the other still shuts it in)
BACK = [t for r in (0.35, 0.6, 0.85) for t in ring(5, 10, r, 'WALL', 'B.Cu', True)]
BOTH = BACK + ring(5, 10, 0.6, 'IN', 'F.Cu') + ring(5, 10, 0.85, 'OUT', 'F.Cu') + [((18, 2), (18, 18), 'F.Cu', 'FAR', False)]


def write(path, copper, protected=()):
    """a two-layer board of 20 by 20 mm with those pads and tracks, each track's uuid its place in the list"""
    pads = ''.join(f'''\t(footprint "t:p" (layer "F.Cu") (at {x} {y})
\t\t(property "Reference" "U{k}" (at 0 -1 0) (layer "F.SilkS"))
\t\t(attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu") (net {NETS.index(n)} "{n}")))\n''' for k, (n, x, y) in enumerate(PADS))
    tracks = ''.join(f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.1){" (locked yes)" if lock else ""} (layer "{layer}") (net {NETS.index(n)}) (uuid "00000000-0000-0000-0000-{k:012d}"))\n'
                     for k, (a, b, layer, n, lock) in enumerate(copper))
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS)) + '\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))\n' + pads + tracks + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}, 'kicad_routing_tools': {'protected_nets': dict.fromkeys(protected, 'bus')}}, f)
    return path


SIZES = dict(track=0.1, via=0.45, drill=0.2, clearance=0.1, grid=0.05)
NONE = {'way': [], 'without': [], 'ground': {}}
with tempfile.TemporaryDirectory() as tmp:
    def ask(copper, nets=('S',), since=None, protected=(), **more):
        at = write(os.path.join(tmp, 'b.kicad_pcb'), copper, protected)
        with contextlib.redirect_stdout(io.StringIO()):
            return WO.ways_from(at, list(nets), since=since and write(os.path.join(tmp, 's.kicad_pcb'), since), **SIZES, **more)
    its = [[5.0, 10.0], [15.0, 10.0]]
    got = ask(BOTH)
    check('1. two nets run round the pad: it is both that go, round the pads of the net, and it has its way then; one that passes farther off is not touched', got == {'way': ['S'], 'without': [], 'ground': {'IN': its, 'OUT': its}}, got)
    check('1. a locked track round it as well: no pass gives it a way, and nothing is taken up', ask(BOTH + ring(5, 10, 0.35, 'WALL', 'F.Cu', True)) == NONE)
    check('1. ...nor for a track of a protected net, nor for another net that is open: the pass lays that one itself',
          ask(BOTH + ring(5, 10, 0.35, 'PAIR', 'F.Cu'), protected=['PAIR']) == NONE and ask(BOTH + ring(5, 10, 0.35, 'OPEN', 'F.Cu'), ('S', 'OPEN'))['ground'] == {})
    past = [((3, 11.5), (7, 11.5), 'F.Cu', 'PAIR', False), ((3, 8.5), (7, 8.5), 'F.Cu', 'WALL', True)]
    check('1. ...nor one that only passes there: it stays as it is, and one that is neither goes', [sorted(ask(BOTH + past, protected=p)['ground']) for p in (['PAIR'], [])] == [['IN', 'OUT'], ['IN', 'OUT', 'PAIR']])
    check('1. ...one like it that is neither goes with the others', sorted(ask(BOTH + ring(5, 10, 0.35, 'PAIR', 'F.Cu'))['ground']) == ['IN', 'OUT', 'PAIR'])
    check('1. ...with one of the two gone the other still shuts it in', all(ask(BACK + BOTH[k:k + 4], since=BACK + BOTH[k:k + 4]) == NONE for k in (12, 16)))
    check('1. what the board the chain began with has stays: the net has no way', ask(BOTH, since=BOTH[:16]) == NONE and ask(BOTH, since=BACK)['way'] == ['S'], ask(BOTH, since=BOTH[:16]))
    two = ask(BOTH + [t for r in (0.35, 0.6, 0.85) for t in ring(10, 4, r, 'WALL', 'B.Cu', True)] + ring(10, 4, 0.6, 'PAIR', 'F.Cu'), ('S', 'OPEN'))
    check('1. two nets shut in: the ground of both together, and that of each by itself', sorted(two['ground']) == ['IN', 'OUT', 'PAIR'] and {n: sorted(its) for n, its in two.get('of', {}).items()} == {'S': ['IN', 'OUT'], 'OPEN': ['PAIR']}, two)
    check('1. ...one net alone: no more is said', 'of' not in got, got)
    check('1. a net that has its way as the board stands: nothing is taken up for it', ask(BACK) == {'way': ['S'], 'without': [], 'ground': {}})
    near = BACK + ring(5, 10, 0.6, 'IN', 'F.Cu')[:3] + ring(5, 10, 0.85, 'PAIR', 'F.Cu')[:3]
    gone = [{k: v for k, v in ask(near, pairs=[('PAIR', 'FAR')], tried=t, last=e).items() if k != 'way'} for t, e in ((False, False), (True, False), (True, True))]
    check('1. ...once every pass has left it open that way is no way: the ground round its pads is cleared all the same, and in the very last a pair near it gives way as well',
          gone == [{'without': [], 'ground': {}}, {'without': [], 'ground': {'IN': its}}, {'without': [['PAIR', 'FAR', [[5.0, 10.0]]]], 'ground': {'IN': its}}], gone)


# ---- 2
class Scripted(AP.ChainEvents):
    """a chain whose passes end as LEAVES says, {tag: a grade}, and whose open nets have the WAYS it says, {(board, the last pass?): ways_from's answer},
    {(board, the last pass?, every pass done?): ...} where that makes a difference"""

    def __init__(self, leaves, ways):
        self.cur, self.steps, self.leaves, self.ways, self.last_iterations, self.runs, self.asked = 'start', [], leaves, ways, 10, [], []
        self.baseline, self.given, self.tried, self.now = "the chain's input", 'given', [], {}

    def grade(self, board):
        return self.now.get(board) or self.leaves.get(board, g('S', 'a pass nobody expected'))

    def run(self, kind, args, tag, **kw):
        self.steps.append(dict(tag=tag, tool=kind))
        self.runs.append((tag, self.cur))
        out, its = tag, self.leaves.get(tag)
        if isinstance(its, list):              # (one grade for each time it runs: the boards of the later ones 'TAG 2', ..)
            n = sum(t == tag for t, _b in self.runs)
            out = tag if n == 1 else f'{tag} {n}'
            self.now[out] = its[n - 1]
        return out, {}, {}

    def accept(self, out):
        self.cur = out or self.cur

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        self.asked.append((board, last, since))
        self.tried.append(tried)
        return {**NONE, **self.ways.get((board, last, tried), self.ways.get((board, last), {}))}


def g(*nets, drc=0, joins=0):
    return dict(open=len(nets), drc=drc, joins=joins, open_nets=[*nets])


def passes(leaves, ways, finish=False, sizes=2):
    """(the board that ships, [(tag, the board it starts from)], what was taken up, the chain)"""
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={}, size_rungs=[
        dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.1, track=0.1)][:sizes])
    ch, taken, real = Scripted(leaves, ways), [], AP.take_up_laid
    AP.take_up_laid = lambda ch, before, after, names, tag, parent, said=None, within=None, near=None: taken.append((before, after, near, parent, said(names, 3, 1))) or f'{after}, {tag}'
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            _, best, _grade = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '-1'], 100.0, finish=finish, pairs=dict(before="the pair step's", laid=[('A_P', 'A_N')]))
    finally:
        AP.take_up_laid = real
    return best, ch.runs, taken, ch


std = {'route': g('S', 'T'), 'route_p2': g('S', 'T')}
FIRST = [('route', 'start'), ('route_p2', 'route')]
ANEW = [('route_floor', 'start'), ('route_floor_p2', 'route_floor')]
ground = {'way': ['S'], 'ground': {'IN': [[5, 10]], 'OUT': [[5, 10], [15, 10]]}}
best, runs, taken, ch = passes({**std, 'route': g('S', 'T', 'U'), 'route_floor_on': g()}, {('route_p2', False): ground})
check('2. a finer size begins on the best board with the ground round the pads cleared, and that closes it', runs == FIRST + [('route_floor_on', 'route_p2, ground_cleared')] and best == 'route_floor_on', runs)
check('2. ...of what the chain has laid, round each net\'s own pads, and it is said on the row of the pass', [t[:4] for t in taken] == [("the chain's input", 'route_p2', {'IN': [(5, 10)], 'OUT': [(5, 10), (15, 10)]}, 'route_floor_on')]
      and '2 mm of 2 pad(s)' in taken[0][4] and '3 track(s), 1 via(s) of 2 net(s)' in taken[0][4], taken)
leaves = {**std, 'route': g('S', 'T', 'U'), 'route_floor_on': g('T', 'V'), 'route_floor': g('S'), 'route_floor_p2': g('S'), 'route_on': g('S'), 'route_last': g()}
best, runs, taken, ch = passes(leaves, {('route_p2', False): ground, ('route_floor', False, True): ground, ('route_floor', True): {**ground, 'without': [['A_P', 'A_N', [[5, 10]]]]}})
check('2. as many open: that board does not ship, the step is laid anew; when all is done one more goes on from the best board then, and the very last with a pair giving way as well',
      runs == FIRST + [('route_floor_on', 'route_p2, ground_cleared')] + ANEW + [('route_on', 'route_floor, ground_cleared'), ('route_last', 'route_floor, pair_stretches, ground_cleared')] and best == 'route_last', runs)
check('2. ...those two are told that a pass left the nets open, and so is the pass of the finer size where one from the same board had joined none', ch.tried == [False, False, True, False, True, True], ch.tried)
best, runs, taken, ch = passes({**std, 'route': g('S', 'T', 'U'), 'route_floor_on': g('S', 'T'), 'route_floor': g('S', 'T', 'V'), 'route_floor_p2': g('S', 'T', 'V')}, {('route_p2', k): ground for k in (False, True)})
check('2. nothing better came of the step laid anew: the same pass from the same board does not run again', [r[0] for r in runs] == ['route', 'route_p2', 'route_floor_on', 'route_floor', 'route_floor_p2'] and best == 'route_p2'
      and all('went on from there before' in ch.skipped[t] for t in AP.LAST_PASSES), (runs, ch.skipped))
best, runs, taken, ch = passes({**std, 'route': g('S', 'T', 'U'), 'route_p2': g('S', 'T', joins=7), 'route_floor_on': g('T', 'V', joins=5), 'route_floor': g('S', 'T', joins=9), 'route_floor_p2': g('S', 'T', joins=9)}, {('route_p2', False): ground})
check('2. as many open and fewer joins lacking: it ships, as any pass does', best == 'route_floor_on', (best, runs))
best, runs, taken, ch = passes({**leaves, 'route_on': g(), 'route_floor_on': g('S', 'T')}, {('route_floor', False, True): ground})
check('2. the first of the two closes the board: the second says why it did not run', best == 'route_on' and ch.skipped['route_last'] == 'no open net left', (runs, ch.skipped))
best, runs, taken, ch = passes({**std, 'start': g('S', 'T'), 'route_floor_on': g()}, {('start', False): ground}, finish=True)
check('2. --finish: what the board that chain began with has is not taken up', taken and taken[0][0] == 'given' and {since for _b, _l, since in ch.asked} == {'given'}, (taken, ch.asked))
real, made = (AP.route_passes, AP.Chain), []
AP.route_passes, AP.Chain = lambda ch, *a, **k: made.append(ch.given), lambda *a, **k: Scripted({}, {})
try:
    for start in ('the start', None):
        AP.run_plan('in', 'out', dict(clearance=0.1, layers=['F.Cu'], layer_costs=[1]), '', finish=True, given=start)
finally:
    AP.route_passes, AP.Chain = real
check('2. ...that is the one --given names, without it the board it is handed', made == ['the start', 'given'], made)

# ---- 3
best, runs, taken, ch = passes({'route': g('S', 'T'), 'route_p2': g()}, {('route', False): ground})
check('3. the second pass goes on from the first with the ground round the pads cleared: it closes the board, and no finer size runs', runs == [('route', 'start'), ('route_p2', 'route, ground_cleared')] and best == 'route_p2'
      and [t[:4] for t in taken] == [("the chain's input", 'route', {'IN': [(5, 10)], 'OUT': [(5, 10), (15, 10)]}, 'route_p2')], (runs, taken))
best, runs, taken, ch = passes({'route': g('S', 'T'), 'route_p2': g('S', 'V'), 'route_floor_on': g()}, {('route', False): ground})
check('3. as many open, others among them: it does not ship, and the finer size begins on the board of the first pass', best == 'route_floor_on' and runs[2] == ('route_floor_on', 'route, ground_cleared') and len(runs) == 3, runs)
best, runs, taken, ch = passes({'route': g('S', 'T', joins=7), 'route_p2': g('S', 'V', joins=5), 'route_floor_on': g()}, {('route', False): ground, ('route_p2', False): ground})
check('3. ...as many open, and fewer joins lacking: it ranks above the first as any pass does, and the finer size begins on it', best == 'route_floor_on' and runs[2] == ('route_floor_on', 'route_p2, ground_cleared') and len(runs) == 3, runs)
best, runs, taken, ch = passes({'route': g('S', 'T'), 'route_p2': g('S', 'V')}, {('route', False): ground}, sizes=1)
check('3. ...with no finer size to come: when all is done the same pass does not run a second time', [q[0] for q in runs] == ['route', 'route_p2'] and best == 'route' and 'went on from there before' in ch.skipped['route_on'], (runs, ch.skipped))
best, runs, taken, ch = passes({'route': g('S', 'T', drc=1), 'route_p2': g('S', 'T')}, {})
check('3. nothing to clear: the second pass is the one it was, and ships for one violation less', runs[1] == ('route_p2', 'route') and best == 'route_p2' and not taken, (runs, taken))
best, runs, taken, ch = passes({'route': g('S', 'T'), 'route_p2': g('S', 'T'), 'route_floor': g('S', 'V'), 'route_floor_p2': g()}, {('route_floor', False): ground})
check('3. the second pass of a finer size likewise', runs[-1] == ('route_floor_p2', 'route_floor, ground_cleared') and best == 'route_floor_p2', runs)
best, runs, taken, ch = passes({'start': g('S', 'T'), 'route': g()}, {('start', False): ground}, finish=True)
check('3. --finish: its first pass goes on from a board with nets open, and begins so', runs == [('route', 'start, ground_cleared')] and best == 'route' and taken[0][0] == 'given', (runs, taken))

# ---- 4
way = {'way': ['S']}
from_there = {('route', False): {'way': ['U']}, ('route_floor_on', False): way, ('route_floor_on 2', False): ground}
best, runs, taken, ch = passes({'route': g(*'STUV'), 'route_p2': g(*'STUV'), 'route_floor_on': [g('S', 'T'), g('T'), g()]}, from_there)
check('4. a pass from the best board joined half of the open nets: the next goes on from what it laid, and so on until none is open; the step is not laid anew', runs == FIRST + [('route_floor_on', 'route'), ('route_floor_on', 'route_floor_on'), ('route_floor_on', 'route_floor_on 2, ground_cleared')]
      and best == 'route_floor_on 3', runs)
best, runs, taken, ch = passes({'route': g(*'STU'), 'route_p2': g(*'STU'), 'route_floor_on': [g('S', 'T'), g()], 'route_floor': g()}, from_there)
check('4. ...one that joined fewer than half: the step is laid anew', runs == FIRST + [('route_floor_on', 'route'), ('route_floor', 'start')] and best == 'route_floor', runs)
best, runs, taken, ch = passes({'route': g('S', 'T'), 'route_p2': g('S', 'T'), 'route_floor_on': [g('S', 'T'), g()]}, {('route', False): way, ('route', False, True): ground})
check('4. ...one that joined none, though a net had a way as the board stands: the ground round its pads is cleared before the step is laid anew', runs == FIRST + [('route_floor_on', 'route'), ('route_floor_on', 'route, ground_cleared')] and best == 'route_floor_on 2', runs)
best, runs, taken, ch = passes({'route': g('S', 'T'), 'route_p2': g('S', 'T'), 'route_floor_on': [g('S', 'T'), g('S', 'V')], 'route_floor': g('S', 'V'), 'route_floor_p2': g('S', 'V'), 'route_last': [g('S'), g()]},
                               {('route', False): way, ('route', False, True): ground, ('route', True): {**way, 'without': [['A_P', 'A_N', [[5, 10]]]]}, ('route_last', False, True): way, ('route_last', True): ground})
check('4. nothing helps: the step is laid anew; the last passes have another turn where they joined half of the open nets, the ground first and a pair only then',
      runs == FIRST + [('route_floor_on', 'route'), ('route_floor_on', 'route, ground_cleared')] + ANEW + [('route_last', 'route, pair_stretches'), ('route_last', 'route_last, ground_cleared')] and best == 'route_last 2', runs)
every = {(b, l, True): ground for b in ('route', 'route_on') for l in (False, True)}
best, runs, taken, ch = passes({'route': g(*'STUVW'), 'route_p2': g(*'STUVW'), 'route_on': [g(*'STUV'), g(*'STU')], 'route_last': g(*'STUV')}, every, sizes=1)
check('4. ...where they joined fewer, they have not: with many nets open one pass a net would go on for hours', [r for r in runs if r[0] in AP.LAST_PASSES] == [('route_on', 'route, ground_cleared'), ('route_last', 'route_on, ground_cleared')] and best == 'route_on', runs)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
