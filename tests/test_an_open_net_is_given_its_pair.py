#!/usr/bin/env python3
"""The autorouter gives up a pair for a net that stays open (py_router/autoroute.py: pairs_in_the_way, route_passes).

  python3 tests/test_an_open_net_is_given_its_pair.py

No pass of the route step moves a pair the pair step laid. A signal whose ball stood between the lanes of three pairs shipped open
through all four passes, the last of them on the board of the one before, where the same pair stood in the same place.

1. WHO IS NAMED: for each net the pair that stands highest among what its failed searches ran into, in any pass; not a pair that only has
   copper near the net's ends (what the record lists after the walls); one pair is named once;
2. THE LAST PASS OF ALL, where a net was open after every pass before it and a pair is named in its way, goes on from the best board
   without that pair, whose two nets are free to rip. Else it is as ever: where the net was joined in one of the passes, where no pair
   is named or none the pair step laid, where there is one size only. No pass is added;
3. ITS BOARD SHIPS with fewer nets open, not with as many, however many violations or joins it lacks less.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP  # noqa: E402

N, BAD = [0], []


def check(what, ok, got=''):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


PAIRS = [('A_P', 'A_N'), ('B_P', 'B_N')]


def by(net, *others, wall=True):
    """the route step's record of NET left open: what its search ran into (WALL), or what the board already had round it"""
    return {'net': net, 'blocked_by': [{'net': o, **({} if wall else {'preexisting': True})} for o in others]}


# ---- 1
for what, said, nets, want in (
        ('the first pair among its walls', [by('S', 'X', 'B_N', 'A_P')], ['S'], [('B_P', 'B_N')]), ('over all passes', [by('S', 'X', 'B_N'), by('S', 'A_N', 'X')], ['S'], [('A_P', 'A_N')]),
        ('one for each net, once', [by('S', 'A_P'), by('T', 'A_N', 'B_P'), by('U', 'B_P')], ['S', 'T', 'U'], PAIRS), ('none for a net nobody asks for', [by('S', 'A_P')], ['T'], []),
        ('none where no pair stands in the way', [by('S', 'X')], ['S'], []), ('none where nothing is said', [], ['S'], []),
        ('a pair the board already had, among the walls', [by('S', *'KLMNO', 'A_P', wall=False)], ['S'], [('A_P', 'A_N')]),
        ('not one that is only near its ends', [by('S', *'KLMNOQ', 'A_P', wall=False)], ['S'], [])):
    got = AP.pairs_in_the_way(said, nets, PAIRS)
    check(f'1. {what}', got == want, got)


class Scripted(AP.ChainEvents):
    """a chain whose passes end as LEAVES says, {tag: (a grade, what stands in the open nets' ways)}"""

    def __init__(self, leaves):
        self.cur, self.steps, self.leaves, self.last_iterations, self.runs = 'start', [], leaves, 10, []

    def grade(self, board):
        return self.leaves[board][0]

    def run(self, kind, args, tag, **kw):
        self.steps.append(dict(tag=tag, tool=kind))
        self.runs.append((tag, self.cur, args))
        return tag, {'blockers': self.leaves[tag][1]}, {}

    def accept(self, out):
        self.cur = out or self.cur

    def no_way(self, board, nets, sizes):
        return {}


def g(*nets, drc=0, joins=0):
    return dict(open=len(nets), drc=drc, joins=joins, open_nets=[*nets])


def passes(leaves, one_size=False, laid=PAIRS):
    """(the board that ships, [(tag, the board it starts from)], {tag: its arguments}, what was taken up)"""
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={n: n for p in PAIRS for n in p},
             size_rungs=[dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.1, track=0.12 if one_size else 0.1)])
    ch, taken, real = Scripted(leaves), [], (AP.take_up_laid, AP.rung_repeats)
    AP.take_up_laid = lambda ch, before, after, names, tag, parent, said=None, within=None: taken.append((before, after, tuple(names), said(names, 1, 1))) or f'{after} without ' + '+'.join(names)
    AP.rung_repeats = lambda *a, **k: one_size
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            _, best, _grade = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '-1'], 100.0, rip=['C_P'], pairs=laid and dict(before="the pair step's", laid=laid))
    finally:
        AP.take_up_laid, AP.rung_repeats = real
    return best, [r[:2] for r in ch.runs], {r[0]: r[2] for r in ch.runs}, taken


# ---- 2
ways = {'route': (g('S', 'T'), [by('S', 'A_P')]), 'route_p2': (g('S', 'T'), []), 'route_floor': (g('S', 'U', 'V'), [by('S', 'X', 'A_N')]), 'route_floor_p2': (g('V'), [])}
best, runs, args, taken = passes(ways)
check('2. the last pass goes on from the best board without the pair, the ones before it are as ever',
      runs == [('route', 'start'), ('route_p2', 'route'), ('route_floor', 'start'), ('route_floor_p2', 'route without A_P+A_N')], runs)
check('2. ...what the pair step laid is what is taken up, and that is said', [t[:3] for t in taken] == [("the pair step's", 'route', ('A_P', 'A_N'))] and 'A_P/A_N' in taken[0][3], taken)
rips = lambda t: args[t][args[t].index('--rip-existing-nets') + 1:][:3]                                     # noqa: E731
costs = lambda t: args[t][args[t].index('--layer-costs') + 1:][:2]                                         # noqa: E731
check('2. ...its two nets may be ripped there, and nowhere before', rips('route_floor_p2') == ['C_P', 'A_P', 'A_N'] and 'A_P' not in rips('route_floor') + rips('route_p2'), rips('route_floor_p2'))
check('2. ...at the arguments of the last pass as ever', costs('route_floor_p2') == costs('route_p2') != costs('route_floor')
      and args['route_floor_p2'][args['route_floor_p2'].index('--track-width') + 1] == '0.1', (costs('route_floor_p2'), costs('route_floor')))
for what, leaves, laid in (
        ('the net was joined in one pass', {**ways, 'route_p2': (g('T'), []), 'route_floor': (g('S', 'U'), ways['route_floor'][1])}, PAIRS),
        ('no pair is named', {**ways, 'route': (g('S', 'T'), []), 'route_floor': (g('S'), [by('S', 'X')])}, PAIRS),
        ('the pair named is none the pair step laid', ways, PAIRS[1:]), ('there is no pair step', ways, None)):
    _best, runs, _args, taken = passes(leaves, laid=laid)
    check(f'2. {what}: the last pass goes on from the one before', runs[-1] == ('route_floor_p2', 'route_floor') and len(runs) == 4 and not taken, runs)
_best, runs, _args, taken = passes({'route': (g('S', 'T'), [by('S', 'B_P')]), 'route_p2': (g('S'), [])}, one_size=True)
check('2. one size only: its second pass is the first to cross a plane, and stays as it is', runs == [('route', 'start'), ('route_p2', 'route')] and not taken, runs)

# ---- 3
check('3. fewer nets open: it ships', best == 'route_floor_p2', best)
best, _runs, _args, _taken = passes({**ways, 'route': (g('S', 'T', drc=3, joins=4), ways['route'][1]), 'route_floor_p2': (g('U', 'V'), [])})
check('3. as many: the board with the pair', best in ('route', 'route_p2'), best)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
