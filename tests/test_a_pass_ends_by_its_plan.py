#!/usr/bin/env python3
"""A LATER PASS OF THE ROUTE STEP ENDS BY ITS OWN PLAN where that leaves more nets without ground than were open before it
(plan_together.plan_run, KICAD_PLAN_FEWER; autoroute.route_passes).

  python3 tests/test_a_pass_ends_by_its_plan.py

Such a pass counts only with fewer nets open. It begins with a plan of all its nets together, made in seconds, and that names the
nets it has a way for only over ground another route keeps. More of them than were open: the search after it has no more ground to
give, and the pass went on for minutes to a board that was thrown away. The nets the plan leaves for another reason (no way on its
grid, a route laid as far as it reaches, a supply pad without a via) are often joined after it and do not count -- but for a pass that
lays every net anew (KICAD_PLAN_ANEW): that one ends where the plan leaves out PLAN_OVER nets more than were open, for any reason.

1. route.py on three nets before a gap for one, and one with no way at all: with KICAD_PLAN_FEWER=1 it ends after its plan (exit 4,
   no board, the two nets named); with 2, as many as it leaves at the gap, it goes on, and lays the copper it lays without the setting.
   With three more nets with no way at all, six are left out where two were open: a pass that lays every net anew ends, another goes on.
2. autoroute.Chain.run: such a step is done and not failed, says why, and has no board. Chain.plan_leaves: what the plan of a pass leaves out, asked
   without the pass: nothing is routed, nothing written, no step of the chain begun. A pass that comes after such a question lays the plan that was
   made for it (plan_together._asked_for), and one with another track's width makes its own. Whoever compares two plans asks for shorter ones, whose
   rounds do not go on where a net is left in others' way; such a one is laid too, but where they would have.
3. route_passes: the number each pass has to come under; the second pass goes on from the board as it stands where the one with the
   ground cleared has ended; a step laid anew at a finer size that has ended has no second pass. It alone is told that it lays every net anew.
5. A PASS THAT ONE AT FINER SIZES FOLLOWS (KICAD_PLAN_LEAVES) and whose plan leaves more than that share of its nets without a route: what the plan has is laid, the others are asked for
   once, no rescue follows, and its summary says how many are left to the finer sizes; the chain tells its first pass so on the board's own rules, and reads it.
4. ...where several nets are shut in and the pass with the ground round all their pads cleared has ended, they are taken one after the
   other: the plan is asked of the ground of each alone, the least first, and the pass runs with the first that leaves fewer nets open.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402
import routing_defaults  # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- got {detail}' if detail != '' and not ok else ''))


NETS = ['', 'A', 'B', 'C', 'SHUT', 'WALL', 'SHUT2', 'SHUT3', 'SHUT4']


def write(path, gap, more=0):
    """A, B and C each from a pad on the left to one on the right of a wall across the board on both layers, open for GAP mm in the middle of F.Cu;
    SHUT, and as many of its kind as MORE says, has a pad in a ring of the wall's copper with more of it underneath, so no way at all"""
    pads = [(n, x, 7 + 3 * k) for k, n in enumerate(NETS[1:4]) for x in (3, 17)]
    shut = [('SHUT', 3, 3, 7), ('SHUT2', 3, 17, 7), ('SHUT3', 17, 3, 13), ('SHUT4', 17, 17, 13)][:1 + more]
    pads += [(n, x, y) for n, at, y, to in shut for x in (at, to)]
    parts = ''.join(f'''\t(footprint "t:p{k}" (layer "F.Cu") (uuid "00000000-0000-0000-0001-{k:012d}") (at {x} {y})
\t\t(property "Reference" "P{k}" (at 0 0 0) (layer "F.SilkS"))
\t\t(attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net {NETS.index(n)} "{n}")))\n''' for k, (n, x, y) in enumerate(pads))
    wall = [((10, 0.4), (10, 10 - gap / 2 - 0.15), 0.3, 'F.Cu'), ((10, 10 + gap / 2 + 0.15), (10, 19.6), 0.3, 'F.Cu'), ((10, 0.4), (10, 19.6), 0.3, 'B.Cu'), *(((x - 1, y), (x + 1, y), 2, 'B.Cu') for _n, x, y, _to in shut),
            *(((x + a, y + b), (x + c, y + d), 0.2, 'F.Cu') for _n, x, y, _to in shut for (a, b), (c, d) in zip([(-.6, -.6), (.6, -.6), (.6, .6), (-.6, .6)], [(.6, -.6), (.6, .6), (-.6, .6), (-.6, -.6)]))]
    tracks = ''.join(f'\t(segment (start {a[0]:g} {a[1]:g}) (end {b[0]:g} {b[1]:g}) (width {w:g}) (locked yes) (layer "{lay}") (net 5) (uuid "00000000-0000-0000-0000-{k:012d}"))\n' for k, (a, b, w, lay) in enumerate(wall))
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS)) + '\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))\n' + parts + tracks + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}}, f)
    return path


ARGS = ['--nets', 'A', 'B', 'C', 'SHUT', '--layers', 'F.Cu', 'B.Cu', '--clearance-ceiling', '0.1', '--track-width', '0.15', '--via-size', '0.45', '--via-drill', '0.2', '--grid-step', '0.05']


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    return sorted([(s.net_id, s.layer, s.width, *sorted([(s.start_x, s.start_y), (s.end_x, s.end_y)])) for s in p.segments] + [(v.net_id, 'via', v.size, (v.x, v.y)) for v in p.vias])


with tempfile.TemporaryDirectory() as tmp:
    src = write(os.path.join(tmp, 'b.kicad_pcb'), 0.4)       # (room for one track of 0.15 and its clearance on both sides)
    env = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_')}

    def route(tag, board=src, args=ARGS, **more):
        out = os.path.join(tmp, tag, 'o.kicad_pcb')
        os.makedirs(os.path.dirname(out))
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), board, out, *args], capture_output=True, text=True, encoding='utf-8', env=dict(env, **more))
        return r.returncode, out if os.path.exists(out) else None, r.stdout + r.stderr
    free, one, two = route('free'), route('one', KICAD_PLAN_FEWER='1'), route('two', KICAD_PLAN_FEWER='2')
    check('1. the plan has room for one of the three at the gap, and a way for the two others over its ground; the fourth net has none', '1 with no way (SHUT), 2 on ground another route keeps' in free[2] and free[1], free[2][-600:])
    check('1. one net was open before: the run ends after its plan, no board written', one[:2] == (routing_defaults.PLAN_ENDED, None) and '1 were open before and the run counts only with fewer, so it ends here' in one[2]
          and 'Plan: 1 of 4 net(s) with a route, and 2 with a way only over ground another route keeps' in one[2], one)
    check('1. two were open: as many, and it goes on, to the same copper as without the number', two[0] == free[0] and two[1] and 'it ends here' not in two[2] and copper(two[1]) == copper(free[1]), two[:2])
    its = [*ARGS[:5], 'SHUT2', 'SHUT3', 'SHUT4', *ARGS[5:]]
    shut = write(os.path.join(tmp, 'shut.kicad_pcb'), 0.4, more=3)
    anew, on = (route(tag, shut, its, KICAD_PLAN_FEWER='2', **more) for tag, more in (('anew', dict(KICAD_PLAN_ANEW='1')), ('on', {})))
    check('1. six left out where two were open, four of them with no way at all: a pass that lays every net anew ends by its plan', anew[:2] == (routing_defaults.PLAN_ENDED, None)
          and 'Plan: 1 of 7 net(s) with a route, 6 without one of their own: 2 were open before, and a run that lays every net anew counts only with fewer, so it ends here' in anew[2], anew)
    check('1. ...one that goes on from a board does not', on[0] == free[0] and on[1] and 'it ends here' not in on[2], on[:2])
    check('1. ...nor one that lays every net anew and leaves out no more than three above that', (lambda r: r[1] and 'it ends here' not in r[2])(route('few', KICAD_PLAN_FEWER='2', KICAD_PLAN_ANEW='1')))

    # ---- 5
    summary = lambda r: [json.loads(t.split(': ', 1)[1]) for t in r[2].splitlines() if t.startswith('JSON_SUMMARY: ')][-1]         # noqa: E731
    light, full = route('light', KICAD_PLAN_LEAVES='0.1'), route('full', KICAD_PLAN_LEAVES='0.8')
    ask = lambda r: 'Per-net fine-parameter rescue' in r[2]                                                                         # noqa: E731
    check('5. three of its four nets left out: what the plan has is laid, the others asked for once, no rescue, and the summary says how many', light[1] and copper(light[1]) and summary(light).get('left_to_finer') == 3
          and summary(light)['quick']['level'] == 1 and '3 of 4 net(s) have no whole route at these sizes' in light[2] and not ask(light), (light[0], summary(light).get('left_to_finer'), light[2][-600:]))
    check('5. ...a share it does not come to: the run as without the setting', 'left_to_finer' not in summary(full) and 'quick' not in summary(full) and ask(free) and ask(full) and copper(full[1]) == copper(free[1]),
          (summary(full).get('left_to_finer'), ask(free), ask(full)))

    import env_knobs
    import route as R
    was, env_knobs.PLAN_LEAVES = env_knobs.PLAN_LEAVES, 0.1
    got = [(left, nets) for nets in (4, 15, 60, 400) for left in range(nets) if not R.leaves_to_finer(left, nets)]
    env_knobs.PLAN_LEAVES = was
    most = {nets: max(left for left, n in got if n == nets) for nets in (4, 15, 60, 400)}
    check('5. ...left to the finer sizes are more than a tenth of the nets, two at the least and twelve at the most', most == {4: 2, 15: 2, 60: 6, 400: 12}, most)

    # ---- 2
    said, real = [], AP.emit
    AP.emit = lambda what, ev: said.append((what, dict(ev)))
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            ch = AP.Chain(src, tmp, clearance=0.1, baseline=src)
            ended = ch.run('route', ['{IN}', '{OUT}', *ARGS], 'route_on', hold=True, fewer=1), ch.ended, ch.cur, ch.steps[-1]
            ch.finer_follows, left = 'route', []
            for tag in ('route', 'route_p2'):
                ch.run('route', ['{IN}', '{OUT}', *ARGS], tag, hold=True)
                left.append(ch.left_to_finer)
                ch.cur = src
            ch.finer_follows = None
            on = ch.run('route', ['{IN}', '{OUT}', *ARGS], 'route_last', hold=True, fewer=2)[0], ch.ended
            ch.end_step()
            steps, files = len(ch.steps), sorted(os.listdir(tmp))
            told = ch.plan_leaves(src, ['{IN}', '{OUT}', *ARGS]) or {'nets': [], 'left': []}
            alone = ch.plan_leaves(src, ['{IN}', '{OUT}', '--nets', 'A', *ARGS[ARGS.index('--layers'):]])
            quiet = len(ch.steps), sorted(os.listdir(tmp))
            # (the steps of a run share a folder: kicad_parser.shared_parses)
            os.environ['KRT_PARSE_STORE'] = os.path.join(tmp, 'store')
            os.makedirs(os.environ['KRT_PARSE_STORE'])
            few, thin = [x for x in ARGS if x not in 'BC'], [{'0.15': '0.14'}.get(x, x) for x in ARGS]
            for args, short in ((ARGS, False), (few, True), (thin, True)):
                ch.plan_leaves(src, ['{IN}', '{OUT}', *args], short=short)
            after = {tag: (ch.run('route', ['{IN}', '{OUT}', *args], tag, hold=True)[0], open(os.path.join(tmp, ch.steps[-1]['log']), encoding='utf-8').read())
                     for tag, args in (('route_asked', ARGS), ('route_wider', [{'0.15': '0.16'}.get(x, x) for x in ARGS]), ('route_few', few), ('route_thin', thin))}
    finally:
        AP.emit = real
        os.environ.pop('KRT_PARSE_STORE', None)
    rows = {ev['tag']: ev for what, ev in said if what == 'AUTOROUTE_STEP' and ev['state'] != 'running'}
    check('2. the chain: the step has no board, and the chain stays on the one before it', ended[0] == (None, None, None) and ended[1] is True and ended[2] == os.path.abspath(src), ended)
    check('2. ...it is done and not failed, and its row says why', rows['route_on']['state'] == 'done' and rows['route_on']['board'] is None and 'error_tail' not in rows['route_on']
          and rows['route_on']['result'].startswith('ended by its own plan: 1 of 4 net(s)') and ended[3]['ok'], rows['route_on'])
    check('2. what a pass would leave open, asked of its plan: the net with no way, and two of the three at the gap', told['nets'] == ['A', 'B', 'C', 'SHUT'] and 'SHUT' in told['left'] and len(told['left']) == 3
          and sum('JSON_PLAN' in str(ev) for _w, ev in said) == 0 and quiet == (steps, files), (told, ch.steps, files))
    check('2. ...of one net there is no plan to make, and no pass is run for the question', alone == {'nets': [], 'left': []}, alone)
    check('2. the pass that comes after the question lays the plan it was asked for, none is made again, and its copper is that of a pass nobody asked about',
          ': the one asked for before the pass)' in after['route_asked'][1] and copper(after['route_asked'][0]) == copper(on[0]),
          ([l for l in after['route_asked'][1].splitlines() if l.startswith('Plan:')], copper(after['route_asked'][0]), copper(on[0])))
    check('2. ...asked for the shorter one, whose rounds do not go on: laid as well where nobody was left in others\' way', ': the one asked for before the pass)' in after['route_few'][1], after['route_few'][1][-900:])
    check('2. ...and where two were, the pass makes its own, and its rounds go on', 'asked for before' not in after['route_thin'][1] and "in others' way" in after['route_thin'][1], after['route_thin'][1][-900:])
    check('2. ...at another width it makes its own', 'routed by a plan made of them together' in after['route_wider'][1] and 'asked for before' not in after['route_wider'][1], after['route_wider'][1][-900:])
    check('2. ...one that goes on is a step like any other', on[0] and on[1] is False and rows['route_last']['board'] == on[0], (on, rows['route_last']))


# ---- 3
class Scripted(AP.ChainEvents):
    """a chain whose passes end as LEAVES says, {tag: the grades of its runs one after the other, None for one that ended by its plan}, with GROUND to clear on the boards named"""

    def __init__(self, leaves, ground, of=None, plans=(), without=(), always=False):
        self.cur, self.steps, self.leaves, self.ground, self.last_iterations, self.runs = 'start', [], {k: list(v) for k, v in leaves.items()}, ground, 10, []
        self.of, self.plans, self.planned, self.without, self.always, self.taken = of, plans, [], list(without), always, []
        self.baseline, self.given, self.now, self.anew = "the chain's input", 'given', {}, []

    def grade(self, board):
        return self.now.get(board, g('S', 'T'))

    def run(self, kind, args, tag, parent=None, hold=False, fewer=None, anew=False):
        self.steps.append(dict(tag=tag, tool=kind))
        self.runs.append((tag, self.cur, fewer))
        self.anew += [tag] * anew
        got = self.leaves[tag].pop(0) if self.leaves.get(tag) else g('S', 'a pass nobody expected')
        self.ended = got is None
        if got is None:
            return None, None, None
        self.now[tag] = got
        return tag, {}, {}

    def accept(self, out):
        self.cur = out or self.cur

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        return {'way': ['S'], 'without': self.without if last or self.always else [], 'ground': {'IN': [[5, 10]]}, **({'of': self.of} if self.of else {})} if board in self.ground else {'way': [], 'without': [], 'ground': {}}

    def plan_leaves(self, board, args):
        self.planned.append(board)
        return {'nets': ['S', 'T', 'U'], 'left': self.plans[board]} if board in self.plans else None


def g(*nets, drc=0, joins=0):
    return dict(open=len(nets), drc=drc, joins=joins, open_nets=[*nets])


def passes(leaves, ground=(), finish=False, groups=None, **more):
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={}, route_groups=groups,
             size_rungs=[dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.1, track=0.1)])
    ch, real = Scripted(leaves, ground, **more), AP.take_up_laid

    def take_up(at, _before, after, _names, tag, _parent, said=None, within=None, near=None):
        if at is ch:
            ch.taken.append(tag)
        return f"{after}, {'without a stretch' if tag == 'pair_stretches' else 'cleared'}" + (f" of {' '.join(sorted(near))}" if near and more else '')
    AP.take_up_laid = take_up
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            _, best, _grade = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '-1'], 100.0, finish=finish, pairs=dict(before='start', laid=[('P', 'N')]) if ch.without else None)
    finally:
        AP.take_up_laid = real
    return best, ch.runs, ch


three = g('S', 'T', 'U')
best, runs, ch = passes(dict(route=[three], route_p2=[None, g('S', 'T')], route_floor_on=[None], route_floor=[g('S')], route_floor_p2=[g()]), ('route', 'route_p2'))
check('3. each pass has to come under the open nets of the best board, the first under none', [(t, f) for t, _b, f in runs] == [('route', None), ('route_p2', 3), ('route_p2', 3), ('route_floor_on', 2), ('route_floor', 2), ('route_floor_p2', 1)], runs)
check('3. ...and the one that lays the step anew at the finer size, it alone, is told so', ch.anew == ['route_floor'], ch.anew)
check('3. no room for all at once: the second pass goes on from the board as it stands', runs[1:3] == [('route_p2', 'route, cleared', 3), ('route_p2', 'route', 3)] and best == 'route_floor_p2', runs)
check('3. ...and at a finer size the step is laid anew', runs[3:5] == [('route_floor_on', 'route_p2, cleared', 2), ('route_floor', 'start', 2)], runs)
best, runs, ch = passes(dict(route=[three], route_p2=[g('S', 'T')], route_floor=[None]))
check('3. the step laid anew ends so as well: no second pass at that size, and the board before it ships', [r[0] for r in runs] == ['route', 'route_p2', 'route_floor'] and best == 'route_p2' and ch.skipped['route_floor_p2'] == 'route_floor ended by its own plan', (runs, ch.skipped))
best, runs, ch = passes(dict(route=[g('S')], route_p2=[g('S')], route_floor=[g(*'STUVW')], route_floor_p2=[g(*'STUV')]))
check('3. the second pass of a size whose first left more: it has to come under the best board of all', runs[-1] == ('route_floor_p2', 'route_floor', 1) and best == 'route', runs)
best, runs, ch = passes(dict(route=[None, g()]), ('start',), finish=True)
check('3. --finish: its first pass likewise, from the board it is handed', runs == [('route', 'start, cleared', 2), ('route', 'start', 2)] and best == 'route', runs)
best, runs, ch = passes(dict(route=[three], route_g2=[three], route_p2=[g('S')], route_p2_g2=[None], route_floor=[None]), groups=[['S'], ['T', 'U']])
check('3. nets routed in groups: the pass is over with the group whose plan has no room, and what the group before it laid does not ship', [(t, f) for t, _b, f in runs] == [('route', None), ('route_g2', None), ('route_p2', 3), ('route_p2_g2', 3), ('route_floor', 3)] and best == 'route_g2', runs)


# ---- 4
of = {'S': {'IN': [[5, 10]], 'OUT': [[5, 10]]}, 'T': {'FAR': [[9, 9]]}, 'U': {'IN': [[5, 10]], 'FAR': [[9, 9]], 'OUT': [[5, 10]]}}
first = dict(route=[three], route_p2=[None, g('U')], route_floor=[g()])
best, runs, ch = passes(first, ('route',), of=of, plans={'route, cleared of FAR': ['S', 'T', 'U', 'V'], 'route, cleared of IN OUT': ['T', 'U'], 'route, cleared of FAR IN OUT': []})
check('4. all at once ended: the nets one after the other, the least to take up first, and the first whose ground alone leaves fewer open is run',
      runs[:3] == [('route', 'start', None), ('route_p2', 'route, cleared of IN', 3), ('route_p2', 'route, cleared of IN OUT', 3)] and ch.planned == ['route, cleared of FAR', 'route, cleared of IN OUT'] and best == 'route_floor', (runs, ch.planned))
best, runs, ch = passes(first, ('route',), of=of, plans={b: ['S', 'T', 'U'] for b in ('route, cleared of FAR', 'route, cleared of IN OUT', 'route, cleared of FAR IN OUT')})
check('4. ...none leaves fewer: the second pass goes on from the board as it stands', runs[1:3] == [('route_p2', 'route, cleared of IN', 3), ('route_p2', 'route', 3)] and len(ch.planned) == 3, (runs, ch.planned))
best, runs, ch = passes(dict(route=[three], route_p2=[g('S')], route_floor=[g()]), ('route',), of=of, plans={'route, cleared of FAR': []})
check('4. ...all at once did not end: no net is asked for alone', runs[1:] == [('route_p2', 'route, cleared of IN', 3), ('route_floor', 'start', 1)] and not ch.planned, (runs, ch.planned))
best, runs, ch = passes(dict(route=[g('S', 'T')], route_p2=[None, g('S', 'T')], route_floor_on=[None], route_floor=[three], route_floor_p2=[None]), ('route', 'route_floor'), of=of, plans={'route_floor, cleared of FAR': []})
check('4. ...not from a board with more open than the best: the second pass of a finer size ends there, and none goes on from the board as it stands', runs[-1] == ('route_floor_p2', 'route_floor, cleared of IN', 2) and not [b for b in ch.planned if 'floor' in b] and best == 'route', (runs, ch.planned))
best, runs, ch = passes(dict(route=[three], route_p2=[three], route_floor_on=[None], route_floor=[g()]), ('route',), of=of, plans={'route, cleared of FAR': []})
check('4. ...not where a finer size begins either: the step is laid anew there', runs[2:] == [('route_floor_on', 'route, cleared of IN', 3), ('route_floor', 'start', 3)] and not ch.planned, (runs, ch.planned))
many = {n: {f'{x}{n}': [[5, 10]] for x in 'ABCDEFGHIJ'[:k + 1]} for k, n in enumerate('ZYXWVUTSRQ')}
best, runs, ch = passes(dict(route=[three], route_p2=[None, three], route_floor_on=[None], route_floor=[None], route_on=[None]), ('route',), of=many)
check('4. of many the few with the least to take up are asked for, in the second pass; in the last ones again, at their sizes', [b.rsplit(' ', 1)[1][-1] for b in ch.planned] == [*'ZYXWVUTS'] * 2, ch.planned)
check('4. ...with none of them the last ones have nothing to begin on, and their rows say so', not {'route_on', 'route_last'} & {t for t, _b, _f in runs} and {ch.skipped.get(t) for t in ('route_on', 'route_last')} == {'a pass at these sizes went on from there before'}, (runs, ch.skipped))
best, runs, ch = passes(dict(route=[three], route_p2=[g('S', 'T')], route_floor_on=[None], route_floor=[None], route_on=[g('S', 'T')], route_last=[g()]), ('route_p2',), of=many, plans={'route_p2, cleared of AZ': ['S'], 'route_p2, cleared of AY BY': ['S']})
check('4. the last ones: all at once ended where the finer size began, so the nets one after the other, none twice', runs[-2:] == [('route_on', 'route_p2, cleared of AZ', 2), ('route_last', 'route_p2, cleared of AY BY', 2)] and best == 'route_last', runs)
best, runs, ch = passes(dict(route=[g('S', 'T')], route_p2=[None, g('S', 'T')], route_floor_on=[None], route_floor=[g()]), ('route',), of=of, without=[['P', 'N', [[5, 10]]]], always=True)
check('4. nothing is taken up of a pair for a pass that does not come', ch.taken.count('pair_stretches') == 1 and [t for t, _b, _f in runs][-2:] == ['route_floor_on', 'route_floor'], (ch.taken, runs))
best, runs, ch = passes(dict(route=[g('S', 'T')], route_p2=[None, g('S', 'T')], route_floor_on=[None], route_floor=[None], route_last=[None, g()]), ('route',), of={k: of[k] for k in 'ST'},
                        plans={'route, without a stretch of N P, cleared of IN OUT': ['T']}, without=[['P', 'N', [[5, 10]]]])
check('4. in the last pass, where a pair gives way as well: the plan is asked of the board without the stretch, the one the pass begins on', runs[-2:] == [('route_last', 'route, without a stretch of N P, cleared of IN', 2),
      ('route_last', 'route, without a stretch of N P, cleared of IN OUT', 2)] and best == 'route_last' and ch.planned[-2:] == ['route, without a stretch of N P, cleared of FAR', 'route, without a stretch of N P, cleared of IN OUT'], (runs, ch.planned))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
