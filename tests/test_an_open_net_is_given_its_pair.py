#!/usr/bin/env python3
"""A differential pair gives way to a net that stays open for it, with the stretch of it that is in the way.

  python3 tests/test_an_open_net_is_given_its_pair.py

No pass of the route step moves a pair the pair step laid, so a pad that one runs round ships open. Taken up whole for it, its two lines
were laid again singly from end to end: of the 16 mm of a memory's clock pair one ran coupled, with the stretch alone 12.

1. THE STRETCH (geometry_utils.stretch): what lies within 2 mm of a pad; a track is cut there, and what is left of it runs at its angle.
2. WHO GIVES WAY (ways_on.ways_from), asked of a board file: a net that is free has its way; one that a pair runs round has it without that pair's
   stretch, and it is said whose, round which pad; one that other copper walls in has none; the pairs that are not in the way are not touched.
   One that a pair walls in together with a track that another pass may lay elsewhere is given the pair only when no other pass is left.
   The board's own distance between holes counts: a via that it forbids is no way.
3. IN THE FILE (autoroute.take_up_laid): the stretch goes, what is left of its tracks and every other copper stays, and that is said.
4. THE LAST PASS (autoroute.route_passes): with every pass done and a net open that has a way only without such a stretch, one more goes on from
   the best board without it; it ships with fewer nets open, not with as many. Without such a pair there is none. A net that no order of routing
   closes past the pairs, but one without such a stretch does, is no reason to end after the first pass: a pad between the two lines of a pair of
   another chip shipped open so, every later pass left out.
5. WHOLE, WHEN THAT DID NOT DO: with a net still open after all of them, a pair is taken up whole and its nets routed as single ones, one last time: the one
   without which the plan of that pass leaves the fewest nets open, and fewer than are (autoroute.Chain.plan_leaves, asked in seconds). A pair takes room
   along its whole way: on a small module with five nets open that closed three, where the stretch round their pads closed none. It ships with fewer nets
   open alone, and where it does, the passes from the best board go on. Never a pair with a track of the board the chain began with, a locked one, one
   matched in length or with an impedance on record, nor a fast one: a net stays open rather, and the run says for which pairs. (A GPIO was joined so by
   the clock pair of a memory, 23 and 21 mm without a via before, 24 mm with 2 and 70 mm with 12 vias after.) The run names the pair it gave up and how much
   of it runs side by side afterwards.
"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402
import ways_on as WO  # noqa: E402
from geometry_utils import off_eight_directions, stretch  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402

N, BAD = [0], []


def check(what, ok, got=''):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


# ---- 1
seg = lambda x0, y0, x1, y1, net=1, layer='F.Cu': Segment(x0, y0, x1, y1, 0.1, layer, net)               # noqa: E731
ends = lambda its: [tuple(round(v, 4) for v in (s.start_x, s.start_y, s.end_x, s.end_y)) for s in its]     # noqa: E731
past, off, all_in, slant = seg(0, 0, 20, 0), seg(0, 5, 20, 5), seg(9, 1, 11, 1), seg(0.05, 10.05, 20.05, -9.95)
gone, vias, left = stretch([(10, 0.5)], [past, off, all_in, slant], [types.SimpleNamespace(x=11, y=0), types.SimpleNamespace(x=13, y=0)])
check('1. a track that passes is cut out round the pad, one farther off is not touched, one wholly near goes whole', gone == [past, all_in, slant] and ends(left[0]) == [(0, 0, 8, 0), (12, 0, 20, 0)]
      and left[1] == [], (gone, left))
check('1. ...what is left of a slanting one runs at its angle, as far off as the others', len(left[2]) == 2 and all(off_eight_directions(s.end_x - s.start_x, s.end_y - s.start_y) < 1e-6 for s in left[2])
      and all(2 <= math.dist(q, (10, 0.5)) < 2.2 for q in ((left[2][0].end_x, left[2][0].end_y), (left[2][1].start_x, left[2][1].start_y))), ends(left[2]))
check('1. ...of the vias those near it', [v.x for v in vias] == [11], vias)
check('1. ...and what is left are tracks of the net, on the layer, as wide', {(s.net_id, s.layer, s.width, s.uuid) for its in left for s in its} == {(1, 'F.Cu', 0.1, '')})


# ---- 2
def ring(x, y, r, net, layers, locked=False):
    """tracks all round a place, on those layers"""
    c = [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]
    return [(a, b, layer, net, locked) for layer in layers for a, b in zip(c, c[1:] + c[:1])]


NETS = ['', 'S', 'FREE', 'SHUT', 'P', 'N', 'WALL', 'DIVE', 'Q_P', 'Q_N', 'GAP', 'BOTH']
PADS = [('S', 5, 10, 'F'), ('S', 15, 10, 'F'), ('FREE', 10, 15, 'F'), ('FREE', 15, 15, 'F'), ('SHUT', 10, 5, 'F'), ('SHUT', 15, 5, 'F'), ('P', 2, 3, 'F'), ('P', 2, 17, 'F'), ('N', 3, 3, 'F'), ('N', 3, 17, 'F'),
        ('WALL', 1, 1, 'F'), ('WALL', 19, 1, 'F'), ('DIVE', 17, 8, 'F'), ('DIVE', 17, 14, 'B'), ('Q_P', 18, 17, 'F'), ('Q_P', 18, 19, 'F'), ('Q_N', 19, 17, 'F'), ('Q_N', 19, 19, 'F'),
        ('GAP', 10, 10, 'F'), ('GAP', 13, 10, 'F'), ('BOTH', 6.5, 15, 'F'), ('BOTH', 6.5, 18, 'F')]
# (S1 stands between the pair's two lines, one round it on each face; SHUT and DIVE in a ring of other copper, DIVE's on the front alone; GAP's has 0.32 mm
# open on the front, room for a track at 0.09 mm from either side and not at 0.15; BOTH has the pair round it on the front and a track of FREE on the back)
COPPER = ring(5, 10, 0.35, 'P', ['F.Cu']) + ring(5, 10, 0.35, 'N', ['B.Cu']) + ring(10, 5, 0.35, 'WALL', ['F.Cu', 'B.Cu'], True) + ring(17, 8, 0.35, 'WALL', ['F.Cu'], True) + ring(10, 10, 0.35, 'WALL', ['B.Cu'], True) + ring(6.5, 15, 0.35, 'N', ['F.Cu']) + ring(6.5, 15, 0.35, 'FREE', ['B.Cu']) + [
    (a, b, 'F.Cu', 'WALL', True) for a, b in (((9.65, 9.65), (10.35, 9.65)), ((9.65, 9.65), (9.65, 10.35)), ((9.65, 10.35), (10.35, 10.35)), ((10.35, 9.65), (10.35, 9.79)), ((10.35, 10.21), (10.35, 10.35)))] + [
    ((2, 3), (4.65, 9.65), 'F.Cu', 'P', False), ((18, 17), (18, 19), 'F.Cu', 'Q_P', False)]


def write(path, copper=COPPER, hole=None):
    """a two-layer board of 20 by 20 mm with those pads and tracks, each track's uuid its number; HOLE: the distance it asks for between holes"""
    pads = ''.join(f'''\t(footprint "t:p" (layer "{f}.Cu") (at {x} {y})
\t\t(property "Reference" "U{k}" (at 0 -1 0) (layer "{f}.SilkS"))
\t\t(attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "{f}.Cu") (net {NETS.index(n)} "{n}")))\n''' for k, (n, x, y, f) in enumerate(PADS))
    tracks = ''.join(f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.1){" (locked yes)" if lock else ""} (layer "{layer}") (net {NETS.index(n)}) (uuid "00000000-0000-0000-0000-{k:012d}"))\n'
                     for k, (a, b, layer, n, lock) in enumerate(copper))
    more = f'\t(via (at 17.5 8) (size 0.3) (drill 0.2) (layers "F.Cu" "B.Cu") (net {NETS.index("WALL")}) (uuid "00000000-0000-0000-0001-000000000000"))\n'
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS)) + '\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))\n' + pads + tracks + more + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_hole_to_hole': hole} if hole else {}}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}}, f)
    return path


SIZES = dict(track=0.1, via=0.45, drill=0.2, clearance=0.1, grid=0.05)
PAIRS = [('Q_P', 'Q_N'), ('P', 'N')]
with tempfile.TemporaryDirectory() as tmp:
    at, asked = write(os.path.join(tmp, 'b.kicad_pcb')), ['S', 'FREE', 'SHUT', 'DIVE']

    def ask(path, nets, pairs=(), **more):
        with contextlib.redirect_stdout(io.StringIO()):
            return WO.ways_from(path, nets, pairs, **{**SIZES, 'since': path, **more})        # (every track as the user drew it: none but the pair's may go)
    alone, got = ask(at, asked), ask(at, asked, PAIRS)
    check('2. on the board as it stands the net that is free has a way, and the one that can dive; no other', alone == {'way': ['DIVE', 'FREE'], 'without': [], 'ground': {}}, alone)
    check('2. the one a pair runs round has one without that stretch, and it is said whose and where', got == {'way': ['DIVE', 'FREE', 'S'], 'without': [['P', 'N', [[5.0, 10.0]]]], 'ground': {}}, got)
    check('2. ...asked for that net alone too, and for a net that has its way no pair is touched', ask(at, ['S'], PAIRS)['way'] == ['S'] and ask(at, ['FREE'], PAIRS) == {'way': ['FREE'], 'without': [], 'ground': {}})
    both = [ask(at, ['BOTH'], PAIRS, last=last) for last in (False, True)]
    check('2. one with another net\'s track in its way as well: the pair stays while a pass is left that may lay that elsewhere, and gives way when none is',
          both == [{'way': [], 'without': [], 'ground': {}}, {'way': ['BOTH'], 'without': [['P', 'N', [[6.5, 15.0]]]], 'ground': {}}] and ask(at, ['S'], PAIRS, last=True) == ask(at, ['S'], PAIRS), both)
    check('2. ...nor for one that other copper walls in as well', ask(write(os.path.join(tmp, 'c.kicad_pcb'), COPPER + ring(5, 10, 0.6, 'WALL', ['F.Cu', 'B.Cu'], True)), ['S'], PAIRS) == {'way': [], 'without': [], 'ground': {}})
    check('2. a gap that a track fits through at a finer clearance alone is a way for a pass at that one, not at this: its own retries go no finer', [ask(at, ['GAP'], clearance=c)['way'] for c in (0.09, 0.15)] == [['GAP'], []])
    wide = write(os.path.join(tmp, 'd.kicad_pcb'), hole=0.5)
    check('2. a via nearer another hole than the board allows is no way', ask(wide, ['DIVE', 'FREE']) == {'way': ['FREE'], 'without': [], 'ground': {}}, ask(wide, ['DIVE', 'FREE']))
    with contextlib.redirect_stdout(io.StringIO()):
        shut = [WO.no_way(p, ['DIVE'], **SIZES) for p in (at, wide)]
    check('2. ...and the same question of what no order of routing closes knows it too', shut[0] == {} and list(shut[1]) == ['DIVE'], shut)
    with contextlib.redirect_stdout(io.StringIO()):
        chain = AP.Chain(at, tmp).ways_from(at, asked, PAIRS, SIZES, since=at), AP.Chain(at, tmp).ways_from(at, ['BOTH'], PAIRS, SIZES, True, at)
        none = AP.Chain(at, tmp).ways_from(os.path.join(tmp, 'no such board'), asked, PAIRS, SIZES)
        shut = AP.Chain(at, tmp).ways_from(at, ['SHUT'], PAIRS, SIZES)
    check('2. the chain has it from a child process, and no way where that fails', chain == ({**got, 'none': False}, {**both[1], 'none': False}) and none == {'way': [], 'without': [], 'ground': {}}, (chain, none))
    check('2. ...it is told where the answer is nothing at all', shut == {'way': [], 'without': [], 'ground': {}, 'none': True}, shut)

    # ---- 3
    long_ = [((2, 3), (2, 9.8), 'F.Cu', 'P', False), ((2, 9.8), (15, 9.8), 'F.Cu', 'P', False)]
    after = write(os.path.join(tmp, 'e.kicad_pcb'), COPPER[:4] + COPPER[4:8] + long_ + [((3, 3), (3, 17), 'F.Cu', 'N', False), ((10, 15), (15, 15), 'F.Cu', 'FREE', False)])
    before, words = write(os.path.join(tmp, 'f.kicad_pcb'), []), []
    ch = types.SimpleNamespace(work=tmp, n=7, end_step=lambda: None, decide=lambda tag, kept, why, **kw: words.append((tag, why, kw['nets'])))
    with contextlib.redirect_stdout(io.StringIO()):
        out = AP.take_up_laid(ch, before, after, ['P', 'N'], 'pair_stretches', 'diffpairs', near={'P': [(5, 10)], 'N': [(5, 10)]}, said=lambda nets, t, v: f'{t} track(s), {v} via(s)')
        pcb = parse_kicad_pcb(out)
    by = lambda n: sorted(tuple(sorted(((s.start_x, s.start_y), (s.end_x, s.end_y)))) for s in pcb.segments if pcb.nets[s.net_id].name == n)       # noqa: E731
    check('3. the stretch goes, and what is left of a track it is cut out of stays, on either side of the pad', by('P') == [((2, 3), (2, 9.8)), ((2, 9.8), (3, 9.8)), ((7, 9.8), (15, 9.8))] and by('N') == [((3, 3), (3, 17))],
          (by('P'), by('N')))
    check('3. ...other nets lose nothing, nor does the board it was made of', by('FREE') == [((10, 15), (15, 15))] and len(parse_kicad_pcb(after).segments) == 12)
    check('3. ...it is the next board of the chain, and that is said', os.path.basename(out) == 'step08_pair_stretches.kicad_pcb' and words == [('diffpairs', '9 track(s), 0 via(s)', ['N', 'P'])] and os.path.exists(out[:-3] + 'pro'), words)
    check('3. ...every track with a mark of its own', len({s.uuid for s in pcb.segments}) == len(pcb.segments) and all(s.uuid for s in pcb.segments))


# ---- 4
class Scripted(AP.ChainEvents):
    """a chain whose passes end as LEAVES says, {tag: a grade, or one for each time it runs: the boards of the later ones are 'TAG 2', ..}, whose open nets have the
    WAYS it says, {board: ways_from's answer}, and whose plans leave what PLANS says, {board: the nets left open}"""

    def __init__(self, leaves, ways, plans=None):
        self.cur, self.steps, self.leaves, self.ways, self.last_iterations, self.runs, self.asked = 'start', [], leaves, ways, 10, [], []
        self.plans, self.planned, self.standing, self.now = plans or {}, [], [], {}         # (STANDING: what the plan is asked of a board with every pair in place)

    def grade(self, board):
        return self.now.get(board) or self.leaves.get(board, g('S', 'a pass nobody expected'))

    def run(self, kind, args, tag, **kw):
        self.steps.append(dict(tag=tag, tool=kind))
        self.runs.append((tag, self.cur, args))
        out, its = tag, self.leaves.get(tag)
        if isinstance(its, list):
            n = sum(r[0] == tag for r in self.runs)
            out = tag if n == 1 else f'{tag} {n}'
            self.now[out] = its[n - 1]
        return out, {}, {}

    def pairs_to_give_up(self, board, pairs, since):
        return list(pairs)

    def plan_leaves(self, board, args):
        (self.planned if ' without ' in board else self.standing).append((board, args))
        return {'nets': [*'STVW'], 'left': self.plans[board]} if board in self.plans else None

    def accept(self, out):
        self.cur = out or self.cur

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        self.asked.append((board, tuple(nets), tuple(pairs), sizes, last))
        return {'way': [], 'without': [], 'ground': {}, **(self.ways.get(board) or {} if last else {})}


PAIRS_ = [('A_P', 'A_N'), ('B_P', 'B_N')]


def g(*nets, drc=0, joins=0):
    return dict(open=len(nets), drc=drc, joins=joins, open_nets=[*nets])


def passes(leaves, ways, sizes=1, laid=(('A_P', 'A_N'), ('B_P', 'B_N')), plans=None, **more):
    """(the board that ships, [(tag, the board it starts from)], {tag: its arguments}, what was taken up, the chain)"""
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={n: n for p in PAIRS_ for n in p}, size_rungs=[
        dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.1, track=0.1)][:sizes], **more)
    ch, taken, real = Scripted(leaves, ways, plans), [], AP.take_up_laid
    AP.take_up_laid = lambda ch, before, after, names, tag, parent, said=None, within=None, near=None: (tag == 'asked' or taken.append((before, after, names, near, said(names, 3, 1)))) and False or (after if 'X_P' in names else f"{after} without {'a stretch' if near else ' '.join(sorted(names))}")
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            _, best, _grade = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '-1'], 100.0, rip=['C_P'], pairs=laid and dict(before="the pair step's", laid=list(laid)))
    finally:
        AP.take_up_laid = real
    return best, [r[:2] for r in ch.runs], {r[0]: r[2] for r in ch.runs}, taken, ch


done = {'route': g('S', 'T'), 'route_p2': g('S'), 'route_last': g()}
walled = {'way': ['S'], 'without': [['A_P', 'A_N', [[5, 10]]], ['A_P', 'A_N', [[7, 10]]]]}
best, runs, args, taken, ch = passes(done, {'route_p2': walled})
check('4. every pass is done and a pair stands in the way: one more goes on from the best board without its stretch',
      runs == [('route', 'start'), ('route_p2', 'route'), ('route_last', 'route_p2 without a stretch')] and best == 'route_last', runs)
check('4. ...of what the pair step laid, round each of the pads, and that is said', [t[:4] for t in taken] == [("the pair step's", 'route_p2', ['A_P', 'A_N'], {'A_P': [(5, 10), (7, 10)], 'A_N': [(5, 10), (7, 10)]})]
      and 'A_P/A_N' in taken[0][4], taken)
check('4. ...asked for the nets that are open there, with the pairs the pair step laid coupled, at the sizes of the pass',
      ch.asked[1:] == [('route_p2', ('S',), (('A_P', 'A_N'), ('B_P', 'B_N')), dict(track=0.12, clearance=0.12, via=0.45, drill=0.2, grid=0.1), last) for last in (False, True)], ch.asked)
its = lambda t, flag, n: args[t][args[t].index(flag) + 1:][:n]                                           # noqa: E731
check('4. ...at the arguments of a second pass, with leave to rip no pair', args['route_last'][2:] == args['route_p2'][2:] and its('route_last', '--rip-existing-nets', 2) == ['C_P', '--layers'], args['route_last'])
for what, grade, ships in (('fewer nets open: it ships', g(), 'route_last'), ('as many: the pair stays whole', g('T'), 'route_p2'), ('as many, one violation less: the pair stays whole', g('T', drc=0), 'route_p2')):
    got = passes({**done, 'route_p2': g('S', drc=1), 'route_last': grade}, {'route_p2': walled})
    check(f'4. {what}', got[0] == ships and got[1][-1][0] == 'route_last', got[:2])
stuck = 'no order of routing closes what is open: S'
for what, start, runs_ in (('that one a pair of the pair step\'s walls in goes on to the pass that takes its stretch up', walled, ['route', 'route_p2', 'route_last']),
                           ('one that has no way without the pairs either: one pass', {'way': [], 'without': []}, ['route'])):
    Scripted.no_way = lambda self, board, nets, sizes: {n: 'walled in' for n in nets if board == 'start'}
    try:
        got = passes(done, {'route_p2': walled, 'start': start})
    finally:
        del Scripted.no_way
    check(f'4. no order of routing closes the open net: {what}', [r[0] for r in got[1]] == runs_ and got[0] == runs_[-1] and (stuck in got[4].skipped.get('route_last', '')) == (len(runs_) == 1), (got[:2], got[4].skipped))
for what, ways, laid in (('no net left open has a way', {}, (('A_P', 'A_N'),)), ('one has it with the pairs as they are: the second pass went on from there', {'route_p2': {'way': ['S'], 'without': []}}, (('A_P', 'A_N'),)),
                         ('there is no pair step', {}, None)):
    got = passes(done, ways, laid=laid)
    check(f'4. {what}: no more passes, and why is said', got[1] == [('route', 'start'), ('route_p2', 'route')] and 'route_last' in got[4].skipped, (got[1], got[4].skipped))
with tempfile.TemporaryDirectory() as tmp:
    at, seen, real = write(os.path.join(tmp, 'g.kicad_pcb')), [], (AP.route_passes, AP.Chain)
    with open(at[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'kicad_routing_tools': {'protected_nets': {'P': 'diff-pair', 'Q_P': 'diff-pair', 'Q_N': 'diff-pair', 'WALL': 'bus'}}}, f)
    its = AP.pairs_routed(at)
    AP.route_passes, AP.Chain = lambda ch, a, L, costs, effort, **kw: seen.append(kw.get('pairs')), lambda *a_, **k: types.SimpleNamespace()
    try:
        for given, more in ((None, its), ('the start', its), ('the start', [])):
            AP.run_plan('in', 'out', dict(clearance=0.1, layers=['F.Cu'], layer_costs=[1], pairs_routed=more), tmp, finish=True, given=given)
    finally:
        AP.route_passes, AP.Chain = real
check('4. --finish: the pairs the chain before it laid coupled, as its steps put them down, give way too, back to the board it started from; without that board none',
      its == [('Q_P', 'Q_N')] and seen == [None, dict(before='the start', laid=its), None], (its, seen))
got = passes({**done, 'route_p2': g()}, {'route_p2': walled})
check('4. nothing is open: nothing is asked', got[1][-1][0] == 'route_p2' and [q[0] for q in got[4].asked] == ['route'] and got[4].skipped.get('route_last') == 'no open net left', got[4].skipped)

# ---- 5
left = {'route': g('S', 'T', 'U'), 'route_p2': g('S', 'T'), 'route_last': g('S', 'V'), 'route_unpaired': g('S')}
plans = {'route_p2 without A_N A_P': ['S'], 'route_p2 without B_N B_P': ['S', 'T']}
best, runs, args, taken, ch = passes(left, {'route_p2': walled}, plans=plans)
check('5. the stretch did not do: one more from the best board without a pair, whole: the one without which the plan leaves the fewest nets open',
      runs[-2:] == [('route_last', 'route_p2 without a stretch'), ('route_unpaired', 'route_p2 without A_N A_P')] and best == 'route_unpaired', (best, runs))
check('5. ...back to the board of the pair step, its nets free to be laid anew, and that is said', taken[-1][:4] == ("the pair step's", 'route_p2', ['A_P', 'A_N'], None)
      and 'A_P/A_N: a net is open after every pass, and without this pair the plan leaves 1 open for 2' in taken[-1][4]
      and args['route_unpaired'][args['route_unpaired'].index('--rip-existing-nets') + 1:][:4] == ['C_P', 'A_P', 'A_N', '--layers'], (taken[-1], args['route_unpaired']))
check('5. ...the plan is asked with the arguments of that pass, each pair by itself', ('route_p2 without A_N A_P', args['route_unpaired']) in ch.planned and [b for b, _a in ch.planned if 'route_p2' in b] == list(plans), ch.planned)
got = passes({**left, 'route_p2': g('S', 'T', drc=1), 'route_unpaired': g('V', 'W')}, {'route_p2': walled}, plans=plans)
check('5. as many open, and a violation less: the pair stays', got[0] == 'route_p2' and got[1][-1][0] == 'route_unpaired' and got[4].given_up == {}, got[:2])
got = passes({**left, 'route_last': g()}, {'route_p2': walled}, plans=plans)
check('5. the stretch did: no further pass', got[1][-1][0] == 'route_last' and got[4].skipped['route_unpaired'] == 'no open net left', (got[1], got[4].skipped))
for what, plans_, laid in (('leaves as many without any pair', {b: ['S', 'T'] for b in plans}, PAIRS_), ('is made for none of them', {b: [] for b in ()}, PAIRS_), ('has no pair to do without', plans, None)):
    got = passes(left, {}, laid=laid, plans=plans_)
    check(f'5. the plan {what}: no further pass, and why is said', got[1][-1][0] == 'route_p2' and 'leaves no fewer nets open' in got[4].skipped['route_unpaired'], (got[1], got[4].skipped))
got = passes({**left, 'route_floor': g('S', 'V'), 'route_floor_p2': g('S', 'V')}, {}, sizes=2, plans=plans)
check('5. after the finer sizes, at those', got[1][-1] == ('route_unpaired', 'route_p2 without A_N A_P') and got[2]['route_unpaired'][got[2]['route_unpaired'].index('--track-width') + 1] == '0.1', got[1])
of = lambda its: [(f'{x}_P', f'{x}_N') for x in its]                                                         # noqa: E731
gone = lambda its: 'route_p2 without ' + ' '.join(sorted(n for p in of(its) for n in p))                    # noqa: E731
asked_of = lambda got: [b for b, _a in got[4].planned if 'route_p2' in b]                                   # noqa: E731
got = passes(left, {}, laid=of('ABC'), plans={gone('ABC'): ['S', 'T', 'C_N'], gone('A'): []})
check('5. more than two pairs: first the lot of them, and with no open net joined then no more is asked', got[1][-1][0] == 'route_p2' and asked_of(got) == [gone('ABC')], (got[1], asked_of(got)))
got = passes(left, {}, laid=of('ABC'), plans={gone('ABC'): ['T', 'B_N'], gone('A'): ['S', 'T'], gone('B'): ['S'], gone('C'): ['T']})
check('5. ...with one joined each of them is', asked_of(got) == [gone(x) for x in ('ABC', 'A', 'B', 'C')] and got[1][-1] == ('route_unpaired', gone('B')), (got[1], asked_of(got)))
ten = 'ABDEFGHIJK'
got = passes(left, {}, laid=of(ten), plans={gone(ten): [], gone(ten[::2]): ['S', 'T'], gone(ten[1::2]): ['K_P'], gone('B'): ['S', 'T'], gone('E'): ['S'], gone('G'): ['S', 'G_P', 'G_N'], gone('I'): ['S', 'T'], gone('K'): ['T']})
check('5. more than are asked of one by one: by halves, the one that joins more, until so few are left; each of these then',
      asked_of(got) == [gone(x) for x in (ten, ten[::2], ten[1::2], *ten[1::2])] and got[1][-1] == ('route_unpaired', gone('E')), (got[1], asked_of(got)))
got = passes(left, {}, laid=of(ten), plans={gone(ten): [], gone(ten[::2]): ['S', 'T'], gone(ten[1::2]): ['S', 'T', 'B_P']})
check('5. ...neither half joins one: no pair by itself does', got[1][-1][0] == 'route_p2' and asked_of(got) == [gone(x) for x in (ten, ten[::2], ten[1::2])], (got[1], asked_of(got)))
got = passes(left, {}, laid=[('X_P', 'X_N'), *PAIRS_[1:]], plans={**plans, 'route_p2': ['S', 'T']})
check('5. ...one of which there is nothing to take up is not asked', [b for b, _a in got[4].planned] == ['route_p2 without B_N B_P'] and [b for b, _a in got[4].standing] == ['route_p2'], (got[4].planned, got[4].standing))
got = passes(left, {}, plans={**plans, 'route_p2': []})
check('5. what is open the plan takes for joined with every pair in place: no pair is given up for its word, and that is said', got[1][-1][0] == 'route_p2' and got[4].planned == [] and got[4].given_up == {}
      and 'what keeps it open is none of them' in got[4].skipped['route_unpaired'], (got[1], got[4].planned, got[4].skipped))
got = passes(left, {}, plans={**plans, 'route_p2': ['T']})
check('5. ...one it does see is reason enough to ask', got[1][-1] == ('route_unpaired', 'route_p2 without A_N A_P'), got[1])
got = passes({**left, 'route_unpaired': [g('S', 'V'), g()]}, {}, plans={'route_p2 without A_N A_P': [], 'route_p2 without B_N B_P': ['S']})
check('5. a pass that does not keep the plan\'s word: the next that promises fewer follows', got[1][-2:] == [('route_unpaired', 'route_p2 without A_N A_P'), ('route_unpaired', 'route_p2 without B_N B_P')] and got[0] == 'route_unpaired 2'
      and got[4].given_up == {'route_unpaired 2': [('B_P', 'B_N')]}, (got[1], got[4].given_up))
got = passes({**left, 'route_floor': g('V', 'W'), 'route_floor_p2': g('V', 'W')}, {}, sizes=2, plans={'route_p2 without A_N A_P': ['S', 'T'], 'route_p2 without B_N B_P': ['S', 'T'], 'route_floor without A_N A_P': ['V', 'W'], 'route_floor without B_N B_P': ['V']})
check('5. none helps on the best board, one does on the best of another size with as many nets open: from there', got[1][-1] == ('route_unpaired', 'route_floor without B_N B_P') and got[0] == 'route_unpaired', (got[1], got[4].planned))
got = passes({**left, 'route_floor': g('V', 'W', 'X'), 'route_floor_p2': g('V', 'W', 'X')}, {}, sizes=2, plans={'route_floor without B_N B_P': []})
check('5. ...one with more open is not asked', got[1][-1][0] == 'route_floor_p2' and not [b for b, _a in got[4].planned if 'floor' in b], (got[1], got[4].planned))
got = passes({**left, 'route_unpaired': [g('S'), g()]}, {}, plans={**plans, 'route_unpaired without B_N B_P': [], 'route_unpaired without A_N A_P': []})
check('5. it joined a net: the passes from the best board go on, and the next pair is asked for the nets still open; one that is given up already is not', got[1][-2:] == [('route_unpaired', 'route_p2 without A_N A_P'), ('route_unpaired', 'route_unpaired without B_N B_P')]
      and got[0] == 'route_unpaired 2' and got[4].given_up == {'route_unpaired': [('A_P', 'A_N')], 'route_unpaired 2': [('A_P', 'A_N'), ('B_P', 'B_N')]}, (got[1], got[4].given_up))
got = passes({**left, 'route_last': g()}, {'route_unpaired': {'way': ['S'], 'without': [['B_P', 'B_N', [[5, 10]]]]}}, plans=plans)
check('5. ...what a pass from there lays has that pair given up too, and is not asked for its stretch', got[1][-1] == ('route_last', 'route_unpaired without a stretch') and got[4].given_up.get('route_last') == [('A_P', 'A_N')]
      and [q[2] for q in got[4].asked if q[0] == 'route_unpaired'] == [(('B_P', 'B_N'),)] * 2, (got[1], got[4].given_up, got[4].asked))

with tempfile.TemporaryDirectory() as tmp:
    line = lambda net, x, lock=False: ((x, 3), (x, 17), 'F.Cu', net, lock)                                # noqa: E731
    both, laid = [line('P', 2), line('N', 3)], [('P', 'N'), ('Q_P', 'Q_N')]

    def may_go(copper=both, first=(), nets=None, ohms=None, link=None, called='P N'):
        """whether the pair P, N may be given up on a board with that copper, the chain begun with FIRST, its nets on record so, as a LINK that a datasheet holds
        together, or CALLED otherwise; and what the chain says it is where it is a fast one"""
        at, was, two = write(os.path.join(tmp, 'h.kicad_pcb'), copper), write(os.path.join(tmp, 'i.kicad_pcb'), list(first)), tuple(called.split())
        for f in (at, was):
            with open(f, encoding='utf-8') as fh:
                t = fh.read()
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write(t.replace('"P"', f'"{two[0]}"').replace('"N"', f'"{two[1]}"'))
        with open(at[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'kicad_routing_tools': {'protected_nets': nets or dict.fromkeys(two, 'diff-pair'), **({'net_impedance': ohms} if ohms else {}),
                                               **({'length_groups': {link: {'nets': [*two], 'tolerance_mm': 0.1}}} if link else {})}}, f)
        ch = AP.Chain(was, tmp, baseline=was)
        its = ch.pairs_to_give_up(at, [two, *laid[1:]], was)
        return getattr(ch, 'held_pairs', {}).get(two, two in its)
    at = write(os.path.join(tmp, 'k.kicad_pcb'), [*both, ((8, 3), (8, 9), 'F.Cu', 'Q_P', False), ((9, 3), (9, 9), 'F.Cu', 'Q_N', False)])
    check('5. ...the shorter first', AP.Chain(at, tmp, baseline=at).pairs_to_give_up(at, laid, write(os.path.join(tmp, 'l.kicad_pcb'), [])) == [('Q_P', 'Q_N'), ('P', 'N')])
    spec = {'ohms': 90.0, 'differential': True, 'pair_gap': 0.1}
    check('5. who may be given up: a pair that is the pair step\'s own work', may_go())
    for what, more in (('with a track of the board the chain began with', dict(first=[line('N', 3)])), ('with a locked track', dict(copper=[line('P', 2), line('N', 3, True)])),
                       ('matched in length', dict(nets={'P': 'diff-pair', 'N': 'length-matched'})), ('with an impedance on record', dict(ohms={'P': spec, 'N': spec}))):
        check(f'5. ...never one {what}', not may_go(**more))
    for what, more in (("a memory's strobe or clock", dict(called='/RAM/DDR-CK_P /RAM/DDR-CK_N')), ('PCIe', dict(called='/M.2/PERp0 /M.2/PERn0')), ('a clock', dict(called='SPICLK_P SPICLK_N')),
                       ('of the link radio on record', dict(link='radio')), ('USB 2, which nothing calls a full-speed one', dict(called='USB_D+ USB_D-')),
                       (True, dict(called='USB_FS_P USB_FS_N')), (True, dict(called='CAN0_P CAN0_N'))):
        got = may_go(**more)
        check(f"5. ...{'nor a fast one: ' + what if what is not True else 'but one that is not'}, {more}", got == what, got)
    board = write(os.path.join(tmp, 'j.kicad_pcb'), [line('P', 2), ((2.2, 3), (2.2, 10), 'F.Cu', 'N', False), ((2.2, 10), (9.2, 17), 'F.Cu', 'N', False)])
    told = AP.of_the_shipped(board, dict(grid=0.1, power_widths={}), board, given_up=[('P', 'N')])['given_up']
    said_ = AP.given_up_said(told)
    check('5. ...and the run says which, and how much of it still runs side by side', told[0]['pair'] == ['P', 'N'] and 6 <= told[0]['side_by_side_mm'] <= 8 and told[0]['mm'] == 16.9 and len(said_) == 1
          and 'the differential pair P / N stood in the way' in said_[0] and f"{told[0]['side_by_side_mm']:g} of 16.9 mm side by side" in said_[0], (told, said_))
    check('5. ...nothing where none was', 'given_up' not in AP.of_the_shipped(board, dict(grid=0.1, power_widths={}), board) and AP.given_up_said(()) == [])
kept_ = Scripted.pairs_to_give_up


def not_the_fast_one(self, board, pairs, since):
    self.held_pairs = {('A_P', 'A_N'): 'PCIe'}
    return [p for p in pairs if p not in self.held_pairs]


Scripted.pairs_to_give_up = not_the_fast_one
try:
    got = passes(left, {'route_p2': walled}, plans={**plans, 'route_p2 without B_N B_P': ['S', 'T']})
finally:
    Scripted.pairs_to_give_up = kept_
check('5. ...and no pass runs where the pair in the way is none of those that may go', got[1][-1][0] == 'route_last' and 'leaves no fewer nets open' in got[4].skipped['route_unpaired'] and [b for b, _a in got[4].planned] == ['route_p2 without B_N B_P'], (got[1], got[4].planned))
check('5. ...it is said which net stays open, and for which pair', 'stay(s) open rather than one of the fast ones: A_P/A_N, PCIe' in got[4].skipped['route_unpaired'] and 'S' in got[4].skipped['route_unpaired'], got[4].skipped['route_unpaired'])
real = AP.lay_supplies
AP.lay_supplies = lambda ch, a, board, grade, nth='', leave=(): (board + ' with its supplies', g('S') if board == 'first' else g())
AP.supplies_reach, had = lambda *a_: {'S', 'T'}, AP.supplies_reach
try:
    ch = types.SimpleNamespace(starts=[(g('S'), 'first'), (g('T'), 'second')], ships_from='first', decide=lambda *a_, **k: None)
    with contextlib.redirect_stdout(io.StringIO()):
        AP.ship_by_supplies(ch, dict(track=0.1), 'first', g('S'))
finally:
    AP.lay_supplies, AP.supplies_reach = real, had
check('5. ...where another start ships for its supplies, the run knows which it was', ch.ships_from == 'second', ch.ships_from)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
