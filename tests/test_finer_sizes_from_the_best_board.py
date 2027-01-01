#!/usr/bin/env python3
"""A finer size begins with the nets still open alone, from the best board so far, before the whole step is laid anew at it
(py_router/autoroute.py: route_passes).

  python3 tests/test_finer_sizes_from_the_best_board.py

Each finer size used to lay the whole step anew from the board it started on. For one ground pin that took 862 seconds and left 24 nets open; the
pass from the best board that came after it took 24 and closed the last. A pass from there joins a net that has a way on that board as it stands, and
none that has not: so that is asked (ways_on.ways_from), and the number of open nets is not.

1. Where an open net has a way on the best board at the finer sizes, a pass goes on from there first, at the arguments of a second pass; it
   closes the board, or the step is laid anew as ever, from its start, with its second pass from that.
2. Where none has, the step is laid anew at once, and the plan's row says why the pass did not run.
3. It ships by the rule of every pass: fewer nets open, then fewer violations, then fewer joins lacking. Where a pair's stretch was taken up for it,
   only with fewer open.
4. Both ways a board has more than one size: the fab's, and under the board's own rules the least they allow, where the question knows it.
   There a first pass whose plan left many nets to the finer sizes (Chain.left_to_finer) is the only one at the first: they go on from its board. Not where no finer size follows.
5. A board that --finish is given is the start itself: nothing goes on from it but the next pass. A size that would route as the one before is not asked.
6. The plan has a row for it before each finer size, and one for each of the last passes, but where --finish is not told what is the user's own.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import autoroute as AP  # noqa: E402

N, BAD = [0], []


def check(what, ok, got=''):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


def g(*nets, drc=0, joins=0):
    return dict(open=len(nets), drc=drc, joins=joins, open_nets=[*nets])


class Scripted(AP.ChainEvents):
    """a chain whose passes end as LEAVES says, {tag: a grade}, and whose open nets have the WAYS it says, {board: ways_from's answer}"""

    def __init__(self, leaves, ways):
        self.cur, self.steps, self.leaves, self.ways, self.last_iterations, self.runs, self.asked = 'start', [], leaves, ways, 10, [], []

    def grade(self, board):
        return self.leaves.get(board, g('S', 'a pass nobody expected'))

    def run(self, kind, args, tag, **kw):
        self.steps.append(dict(tag=tag, tool=kind))
        self.runs.append((tag, self.cur, args))
        return tag, {}, {}

    def accept(self, out):
        self.cur = out or self.cur

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        self.asked.append((board, sizes, last))
        return {'way': [], 'without': [], 'ground': {}, **self.ways.get(board, {})}


def passes(leaves, ways, finish=False, repeats=False, **more):
    """(the board that ships, [(tag, the board it starts from)], {tag: its arguments}, the chain)"""
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={}, size_rungs=[
        dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.1, track=0.1)])
    a.update(more)
    ch, real = Scripted(leaves, ways), (AP.take_up_laid, AP.rung_repeats)
    AP.take_up_laid, AP.rung_repeats = lambda ch, before, after, *a_, **k: f'{after} without a stretch', lambda *a_, **k: repeats
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            _, best, _grade = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '-1'], 100.0, finish=finish, pairs=None if finish else dict(before='pairs', laid=[('A_P', 'A_N')]))
    finally:
        AP.take_up_laid, AP.rung_repeats = real
    return best, [r[:2] for r in ch.runs], {r[0]: r[2] for r in ch.runs}, ch


std = {'route': g('S', 'T', 'U'), 'route_p2': g('S', 'T')}
way = lambda *nets: {'way': [*nets], 'without': []}                                                       # noqa: E731
FIRST = [('route', 'start'), ('route_p2', 'route')]

# ---- 1
best, runs, args, ch = passes({**std, 'route_floor_on': g()}, {'route_p2': way('S')})
check('1. one of the open nets has a way on the best board: a pass goes on from there, and where it closes the board it is the last', runs == FIRST + [('route_floor_on', 'route_p2')] and best == 'route_floor_on', runs)
its = lambda t, flag, n: args[t][args[t].index(flag) + 1:][:n]                                            # noqa: E731
check('1. ...at the finer sizes, over every layer a second pass may use', its('route_floor_on', '--track-width', 1) == ['0.1'] and its('route_floor_on', '--clearance-ceiling', 1) == ['0.1']
      and its('route_floor_on', '--layer-costs', 2) == its('route_p2', '--layer-costs', 2) != its('route', '--layer-costs', 2), args['route_floor_on'])
check('1. ...the question was put at those sizes', ch.asked[1:] == [('route_p2', dict(track=0.1, clearance=0.1, via=0.45, drill=0.2, grid=0.1), False)], ch.asked)
check('1. ...and the plan\'s other rows say why they did not run', all(ch.skipped.get(t) == 'no open net left' for t in ('route_floor', 'route_floor_p2', 'route_on', 'route_last')), ch.skipped)
best, runs, args, ch = passes({**std, 'route_floor_on': g('T'), 'route_floor': g('U', 'V'), 'route_floor_p2': g('U')}, {'route_p2': way('S')})
check('1. it leaves one open: the step is laid anew from its start, and its second pass goes on from that, as ever',
      runs == FIRST + [('route_floor_on', 'route_p2'), ('route_floor', 'start'), ('route_floor_p2', 'route_floor')] and its('route_floor', '--layer-costs', 2) == its('route', '--layer-costs', 2), runs)
check('1. ...and the best board of all ships, the first of two alike', best == 'route_floor_on', best)
check('1. ...every start\'s best board is kept for the supplies\' step', [b for _g, b in ch.starts] == ['route_p2', 'route_floor_on', 'route_floor_p2'], ch.starts)

# ---- 2
best, runs, _args, ch = passes({**std, 'route_floor': g('S'), 'route_floor_p2': g()}, {})
check('2. none has a way: the step is laid anew at once', runs == FIRST + [('route_floor', 'start'), ('route_floor_p2', 'route_floor')] and best == 'route_floor_p2', runs)
check('2. ...and that is said', 'no net left open has a way on the best board' in ch.skipped['route_floor_on'], ch.skipped)
for first, ran in ((True, [('route', 'start')]), (False, FIRST)):
    best, runs, _args, ch = passes({**std, 'route_floor': g('S'), 'route_floor_p2': g()}, {'route': {'none': first}})
    check(f'2. the question of the board of the first pass answered with {"nothing at all: no second one at its sizes" if first else "something: there is one"}', runs[:len(ran) + 1] == ran + [('route_floor', 'start')]
          and ('has a way on the board of route' in ch.skipped.get('route_p2', '')) == first and best == 'route_floor_p2', (runs, ch.skipped.get('route_p2')))

# ---- 3
for what, grade, out, ships in (('as many open', g('S', 'T'), way('S'), 'route_p2'), ('as many, one join less', g('S', 'T', joins=0), way('S'), 'route_floor_on'),
                                ('as many, one join less, and a pair\'s stretch taken up', g('S', 'T', joins=0), {'way': ['S'], 'without': [['A_P', 'A_N', [[1, 1]]]]}, 'route_p2'),
                                ('one less, and a stretch', g('T', joins=9), {'way': ['S'], 'without': [['A_P', 'A_N', [[1, 1]]]]}, 'route_floor_on')):
    joins = 0 if what == 'as many open' else 1
    best, runs, _args, ch = passes({'route': g('S', 'T', 'U'), 'route_p2': g('S', 'T', joins=joins), 'route_floor_on': grade, 'route_floor': g('S', 'T', 'V'), 'route_floor_p2': g('S', 'T', 'V')}, {'route_p2': out})
    start = 'route_p2 without a stretch' if out['without'] else 'route_p2'
    check(f'3. {what}: {ships} ships', best == ships and ('route_floor_on', start) in runs, (best, runs))

# ---- 4
least = [dict(name='board', clearance=0.2, track=0.2), dict(name='least', clearance=0.2, track=0.15, via=0.4, drill=0.2)]
best, runs, args, ch = passes({**std, 'route_least_on': g()}, {'route_p2': way('S', 'T')}, board_rules=True, clearance=0.2, track=0.2, via=0.6, drill=0.3, size_rungs=least)
check('4. under the board\'s own rules: the least they allow, from the best board', runs == FIRST + [('route_least_on', 'route_p2')] and its('route_least_on', '--via-size', 1) == ['0.4']
      and its('route_least_on', '--escalation', 1) == ['board'], runs)
check('4. ...and the question is told that they are kept', ch.asked[1:] == [('route_p2', dict(track=0.15, clearance=0.2, via=0.4, drill=0.2, grid=0.1, own_rules=True), False)], ch.asked)

own = dict(board_rules=True, clearance=0.2, track=0.2, via=0.6, drill=0.3, size_rungs=least)
run = Scripted.run
Scripted.run = lambda ch, kind, args, tag, **kw: (setattr(ch, 'left_to_finer', 9 if tag == ch.finer_follows else 0), run(ch, kind, args, tag, **kw))[1]
best, runs, _args, ch = passes({'route': g(*'STUVWXYZ'), 'route_least_on': g()}, {'route': way('S', 'T')}, **own)
check('4. ...the plan of the first pass left many nets out: no second at its sizes, the least go on from its board', runs == [('route', 'start'), ('route_least_on', 'route')] and best == 'route_least_on'
      and 'left 9 nets without a route at these sizes' in ch.skipped['route_p2'], (runs, ch.skipped))
best, runs, _args, ch = passes({'route': g(), 'route_least_on': g()}, {}, **own)
check('4. ...not where that pass closed the board', runs == [('route', 'start')] and ch.skipped['route_p2'] == 'no open net left', (runs, ch.skipped))
for what, more in (('one size alone', dict(own, size_rungs=least[:1])), ('the fab\'s sizes', {})):
    _best, runs, _args, ch = passes({**std, 'route_floor_on': g()}, {'route_p2': way('S', 'T')}, **more)
    check(f'4. ...nor at {what}', runs[:2] == FIRST and ch.finer_follows is None, (runs, ch.finer_follows))
Scripted.run = run

# ---- 5
given = {'start': g('S', 'T'), 'route': g('S', 'T'), 'route_floor': g('S'), 'route_floor_p2': g('S')}
_best, runs, _args, ch = passes(given, {'start': way('S')}, finish=True)
check('5. the best board is the start itself: the next pass begins there', runs == [('route', 'start'), ('route_floor', 'start'), ('route_floor_p2', 'route_floor')] and 'starts from that board' in ch.skipped['route_floor_on'],
      (runs, ch.skipped))
_best, runs, _args, ch = passes({**std}, {'route_p2': way('S')}, repeats=True, size_rungs=[dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.1, track=0.12)])
check('5. sizes that would route as those before: neither pass, nor a last one where no pair is in the way', runs == FIRST and 'routes as the standard sizes did' in ch.skipped['route_floor_on'] and 'route_last' in ch.skipped, (runs, ch.skipped))

# ---- 6
with contextlib.redirect_stdout(io.StringIO()):
    read = AP.analyze(os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb'))
for what, pairs, finish, last in (('a board without pairs', [], False, ['route_on', 'route_last']), ('one with', ['A_P', 'A_N'], False, ['route_on', 'route_last', 'route_unpaired']), ('--finish, whose pairs are the user\'s own', ['A_P', 'A_N'], True, []),
                                  ('--finish with --given, whose pairs are the chain\'s', None, True, ['route_on', 'route_last', 'route_unpaired'])):
    rows = [r for r in AP.plan_steps(dict(read, pair_nets=pairs or ['A_P', 'A_N'] * (pairs is None), globs={**read['globs'], 'A_P': 'A_P', 'A_N': 'A_N'}, **({'pairs_routed': [('A_P', 'A_N')]} if pairs is None else {})),
                                     finish=finish)['steps'] if r['tool'] == 'route' and r['tag'] not in ('route_supplies', 'route_again', 'rails', 'kicad_links')]
    check(f'6. {what}: the plan has them in the order they run, each only if it is called for', [r['tag'] for r in rows] == ['route', 'route_p2', 'route_floor_on', 'route_floor', 'route_floor_p2', *last]
          and all(r['optional'] for r in rows[1:]), [(r['tag'], r['optional']) for r in rows])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
