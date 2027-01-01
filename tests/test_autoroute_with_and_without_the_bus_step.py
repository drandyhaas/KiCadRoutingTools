#!/usr/bin/env python3
"""THE BUS STEP RUNS ONLY WHERE IT IS ASKED FOR: the autorouter routes a board's buses by it with --bus-step (from the start) and with --bus-step-too: then the whole
chain runs once more with the step, and the better board of the two ships (autoroute.WithTheBuses). With a net open that can be routed, before a finer size is tried;
else once the first chain is done.

  python3 tests/test_autoroute_with_and_without_the_bus_step.py

The step takes minutes, so the chain without it runs first: its board stands at the output while the other runs.

1. the plan: with no flag there is no bus step and no second chain, on a board with a ball array too. With --bus-step-too the second chain is a row after the
   passes at the first sizes, an optional one, on a board with a ball array; none with --keep-placement (the bus step moves parts), nor on a board without such an
   array, nor in the chain on from a bus step's own board (awx/chain_after_bus.py). The flag beside --bus-step, --no-bus-step or --finish is refused.
2. when it runs, with scripted chains. After the first sizes: not where every net is joined, nor where those open are none any route can join (`as_drawn`), or
   have no way on the board as it came; one that only the first chain's own copper shuts in (`no_way`) is asked about again there, and counts; so do one with a
   ball of an array, whose way out is a fan-out's, and one that KiCad alone finds open. At the end of the first chain in all these cases too: then the first
   one's finished board stands at the output, and none of the second's takes its place before the two are weighed. Not where the step finds no bus, or lacks
   OR-Tools: the run says what it lacks. Once a run. Before it begins the run says so and how long it may take.
3. which board ships: the one with fewer nets open, then fewer violations, then fewer joins lacking; on a level the one with less copper, a via counted as the
   router counts it; on a level still the first. A second chain whose bus step was not kept, none of whose route passes finished, or that ended with an error,
   does not, and the run says so.
4. run_plan of a second chain ends at a bus step that is not kept: no fan-out, no route step, and what it had planned is said to be skipped, and why. A kept
   one goes on. Its steps' events stand under its row, which starts with what the chain means to run.
5. route_passes: the run turns once the passes at the first sizes are done, with a net open, before any finer pass; where that chain's board is whole no pass
   follows, else all the others do. With nothing open it is not asked, and with no finer size it is before the last passes.
6. the whole run (main) with two scripted chains on a small board: the board written is the better one's, the summary names it, tells of both, and the last
   lines say which ships and why; while the second chain runs the first one's board stands at the output.
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402

BAD, N = [], [0]
ARRAY = os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb')
NO_ARRAY = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- got {detail}' if detail != '' and not ok else ''))


# ---- 1
def planned(argv):
    """the rows of the plan that ARGV prints"""
    r = subprocess.run([sys.executable, '-X', 'utf8', *argv], capture_output=True, text=True)
    m = re.search(r'^AUTOROUTE_PLAN: (\{.*\})$', r.stdout, re.M)
    if not m:
        raise SystemExit(f'BROKEN TEST: no plan from {argv[0]}: exit {r.returncode}\n{r.stdout[-800:]}\n{r.stderr[-800:]}')
    return [(s['tag'], s['tool'], s['optional']) for s in json.loads(m.group(1))['steps']]


def rows(board, *flags):
    with tempfile.TemporaryDirectory() as tmp:
        return planned([os.path.join(ROOT, 'py_router', 'autoroute.py'), board, os.path.join(tmp, 'o.kicad_pcb'), '--dry-run', *flags])


TOO = '--bus-step-too'
its = {how: rows(ARRAY, *how) for how in ((), ('--no-bus-step',), ('--finish',), (TOO,), (TOO, '--keep-placement'), (TOO, '--floor-first'))}
unasked = [t for how in ((), ('--no-bus-step',), ('--finish',)) for t, *_r in its[how]]
check('1. with no flag there is no bus step and no second chain, on a board with a ball array too', not {'bus', 'with_bus'} & set(unasked) and its[()] == its[('--no-bus-step',)], unasked)
check('1. ...and nobody turned the default round', AP.routing_defaults.BUS_STEP is False)
tags = [t for t, *_r in its[(TOO,)]]
at = tags.index('with_bus') if 'with_bus' in tags else 0
check('1. with --bus-step-too the second chain is a row between the passes at the first sizes and the finer ones, an optional one',
      its[(TOO,)][at] == ('with_bus', 'chain', True) and tags[at - 2:at] == ['route', 'route_p2'] and tags[at + 1] == 'route_floor_on' and 'bus' not in tags, tags)
floor = [t for t, *_r in its[(TOO, '--floor-first')]]
check('1. ...with one size alone it stands before the passes the supplies give way in', floor[floor.index('with_bus') - 1:floor.index('with_bus') + 2] == ['route_p2', 'with_bus', 'route_narrow_on'], floor)
check('1. ...none with --keep-placement, nor on a board without a ball array', not any(t == 'with_bus' for t, *_r in its[(TOO, '--keep-placement')] + rows(NO_ARRAY, TOO)), its)
for other in ('--bus-step', '--no-bus-step', '--finish'):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), ARRAY, 'o.kicad_pcb', '--dry-run', TOO, other], capture_output=True, text=True)
    check(f'1. ...refused beside {other}', r.returncode == 2 and '--bus-step-too runs a chain without the bus step and one with it' in r.stderr, (r.returncode, r.stderr[-300:]))
with tempfile.TemporaryDirectory() as tmp:
    pre, bus = (os.path.join(tmp, n + '.kicad_pcb') for n in ('pre', 'bus'))
    for b in (pre, bus):
        shutil.copyfile(ARRAY, b)
    os.makedirs(bus[:-len('.kicad_pcb')] + '.bus')
    with open(os.path.join(bus[:-len('.kicad_pcb')] + '.bus', 'summary.json'), 'w') as f:
        json.dump({'buses': []}, f)
    after = planned([os.path.join(ROOT, 'awx', 'chain_after_bus.py'), pre, bus, os.path.join(tmp, 'o.kicad_pcb'), '--dry-run'])
check("1. nor in the chain on from a bus step's own board: that one has had its bus step", len(after) > 3 and not any(t == 'with_bus' for t, *_r in after), after)

# ---- 2, 3
SAID, REAL = [], AP.emit
AP.emit = lambda what, ev: SAID.append((what, dict(ev)))


class Told(AP.ChainEvents):
    def __init__(self, ways=None, never=()):
        self.steps, self.n, self.never, self.asked = [], 3, never, []
        self.asked_ways.update(ways or {})

    def no_way_on(self, board, nets, sizes):
        self.asked.append((board, nets, sizes))
        return {n: 'shut in by the board' for n in nets if n in self.never}


class Stands:
    """the output path, scripted: what it was given"""
    path = None

    def __init__(self):
        self.given = []

    def takes(self, ch, grade, board, finished=False):
        self.given.append((grade['open'], board, finished))


SIZES = dict(track=0.127, clearance=0.1, via=0.45, drill=0.2, grid=0.1)
OPEN = {'buses': [{'src': 'U1', 'dest': 'U2', 'nets': 20}]}


def routed(open_=(), drc=0, joins=None, links=None, drawn=(), ways=None, never=(), copper=(10, 100.0), note=None, final='a.kicad_pcb', no_buses=None, arrays=()):
    """a finished chain, as whole_chain returns it. WAYS: what it said of the nets it found no way for, NEVER: those that have none on the board as it came"""
    grade = None if final is None else {'open': len(open_), 'open_nets': list(open_), 'drc': drc, 'joins': len(open_) if joins is None else joins, 'as_drawn': {'nets': dict.fromkeys(drawn, 'x')}}
    r = AP.Routed(Told(ways, never), dict(SIZES, parts=[(ref, 'bga', 0.8) for ref in arrays]), {'steps': [{'tag': 'with_bus'}]}, TMP, final, grade)
    r.links, r.note, r.ch.no_buses, r.copper = links, note, no_buses, lambda: copper
    return r


def run_of(first, second=None, bus=None, finer=True, over=0.0, end=None):
    """a run whose FIRST chain stands so when its passes at the first sizes are done (FINER) or at its end, OVER seconds after it began, and whose second one comes to
    SECOND; END: the first one once it has gone on. The run, as WithTheBuses has it, with what it did as attributes"""
    SAID.clear()
    ran, said = [], io.StringIO()
    work = first.work = tempfile.mkdtemp(dir=TMP)
    real = AP.whole_chain, AP.read_board, AP.plan_steps

    def chain(args, a, plan, src, out, work, row=None, stands=None, buses=None):
        ran.append((src, work, row, stands, buses))
        if isinstance(second, Exception):
            raise second
        return second
    AP.whole_chain = chain
    AP.read_board = lambda args, board, how: {'bus': OPEN if bus is None else bus} if how else {}
    AP.plan_steps = lambda *_a, **_k: {'steps': [{'tag': 'planes'}, {'tag': 'bus'}]}
    w = AP.WithTheBuses(types.SimpleNamespace(effort_factor=2.0, keep_placement=False), first.a, first.plan, BOARD, Stands(), work, time.time() - over)
    try:
        with contextlib.redirect_stdout(said), contextlib.redirect_stderr(io.StringIO()):
            w.whole = w.turn(first, finer=True) if finer else None
            ship = None if w.whole and not end else w.ships(end or first)
            if w.whole:
                ship = w.ships(first)
    finally:
        AP.whole_chain, AP.read_board, AP.plan_steps = real
    if ran:         # (with a net open its boards may stand at the output; else the first one's, finished, does)
        assert len(ran) == 1 and ran[0] == (os.path.join(work, 'with_bus', 'input.kicad_pcb'), os.path.join(work, 'with_bus'), 'with_bus', w.stands if w.turned['open'] else None,
                                            None) and os.path.isfile(ran[0][0]), ran
    w.ran, w.said = bool(ran), said.getvalue()
    w.rows = [ev for what, ev in SAID if what == 'AUTOROUTE_STEP' and ev['tag'] == 'with_bus']
    w.why = [ev['why'] for what, ev in SAID if what == 'AUTOROUTE_DECISION' and ev['tag'] == 'with_bus']
    w.whose, w.lines = 'second' if ship is second and second is not None else 'first', AP.said_of_two(ship.turned) if ship.turned else []
    if ran:
        assert [p['tag'] for p in w.rows[0]['steps']] == ['with_bus:planes', 'with_bus:bus'] and w.rows[0]['state'] == 'running', w.rows
    return w


NETS = ['', 'A', 'B']


def write(path, joined):
    """two nets of two pads each, P0 and P1, P2 and P3; those of JOINED have a track, and a 'via' in it one on A's"""
    pads = [(n, x, 5 * i) for i, n in enumerate(NETS) if n for x in (3, 17)]
    parts = ''.join(f'''\t(footprint "t:p{k}" (layer "F.Cu") (uuid "00000000-0000-0000-0001-{k:012d}") (at {x} {y})
\t\t(property "Reference" "P{k}" (at 0 0 0) (layer "F.SilkS")) (attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net {NETS.index(n)} "{n}")))\n''' for k, (n, x, y) in enumerate(pads))
    tracks = ''.join(f'\t(segment (start 3 {5 * NETS.index(n)}) (end 17 {5 * NETS.index(n)}) (width 0.2) (layer "F.Cu") (net {NETS.index(n)}) (uuid "00000000-0000-0000-0002-{NETS.index(n):012d}"))\n' for n in joined if n in NETS)
    tracks += '\t(via (at 10 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1) (uuid "00000000-0000-0000-0002-000000000009"))\n' * ('via' in joined)
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS)) + '\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "00000000-0000-0000-0003-000000000001"))\n'
                + parts + tracks + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}}, f)
    return path


def tracks_of(path):
    """the nets, by number, that have a track on the board at PATH"""
    with open(path, encoding='utf-8') as f:
        return sorted(set(re.findall(r'\(segment .*?\(net (\d)\)', f.read())))


with tempfile.TemporaryDirectory() as TMP:
    BOARD = write(os.path.join(TMP, 'b.kicad_pcb'), [])
    good = routed()
    for finer in (True, False):
        when = 'after the first sizes' if finer else 'at the end'
        for what, first in (('every net is joined', routed()), ('what is open no route can join as the board is drawn', routed(links={'D': 1}, drawn=['D'])),
                            ('what is open has no way on the board as it came', routed(['W'], ways={'W': 'shut in'}, never=['W']))):
            first.copper = lambda: (11, 100.0)
            w = run_of(first, good, finer=False)
            check(f'2. {what}: at the end the second chain runs, and the better board ships', (w.whose, w.ran, w.rows[-1]['state'], w.turned['open']) == ('second', True, 'done', [])
                  and w.lines[0].startswith('two chains were run, for the board has a bus. Without the bus step: ') and w.why == [w.lines[-1]], (w.whose, w.ran, w.rows, w.lines))
            check('2. ...the first one\'s board stands at the output, finished, and none of the second takes its place before', w.stands.given == [(first.rank()['open'], first.final, True)], w.stands.given)
            check('2. ...and before it begins the run says so', w.rows[0]['result'].endswith('The first one has taken 1 minute, and its board stands at the output, finished; this one may take '
                                                                                             'some 3 minutes. Stopped before it ends, the run leaves that board'), w.rows[0]['result'])
            w = run_of(first, good, {'buses': [], 'not_taken': []}, finer=False)
            check('2. ...not where the board has no bus: its row says so, and the run nothing', (w.whose, w.ran, len(w.rows), w.rows[-1]['state'], w.rows[-1]['reason'], w.lines, w.turned)
                  == ('first', False, 1, 'skipped', AP.NO_BUS, [], None), (w.whose, w.ran, w.rows, w.lines))
            w = run_of(first, good, {'buses': [{'nets': 9}], 'missing': 'the bus step needs ortools: not installed'}, finer=False)
            check('2. ...it has one, but OR-Tools is not there: the last line says so', (w.whose, w.ran, w.lines) == ('first', False, [
                'the board has a bus, and the chain with the bus step gave no board: the bus step needs ortools: not installed']), (w.rows, w.lines))
            if finer:
                asked = run_of(first, good, end=routed(note='no route pass finished'))
                check(f'2. {what}, {when}: not yet', (asked.whole, asked.ran) == (False, False), (asked.whole, asked.ran))
        check('2. ...that is asked of the board as it came, at the finest sizes of the route step, and only of the nets this chain found no way for',
              {*map(str, first.ch.asked)} == {str((BOARD, ['W'], SIZES))}, first.ch.asked)
        for what, first in (('a net is open', routed(['A', 'W'], ways={'W': 'shut in', 'A': None}, never=['W'])), ('KiCad alone finds one open', routed(links={'K': 2})),
                            ('one is shut in by the copper of the first chain alone', routed(['P'], ways={'P': 'walled in by Q (protected)'})),
                            ('one with a ball of an array is shut in, whose way out is a fan-out\'s', routed(['A'], ways={'A': 'walled in'}, never=['A'], arrays=['P0']))):
            w = run_of(first, good, finer=finer)
            check(f'2. {what}, {when}: the second chain runs, from the board as it came, and its whole board ships', (w.whose, w.ran, w.rows[-1]['state'], w.rows[-1]['result'])
                  == ('second', True, 'done', '0 open, 0 DRC') and w.why == [w.lines[-1]], (w.whose, w.ran, w.rows, w.lines))
    w = run_of(routed(['A']), good, over=640)
    words = ('the whole chain begins once more, now with the bus step (U1 -> U2). The first one has taken 11 minutes and waits, its finer sizes not tried yet; '
             'this one may take some 13 minutes. Stopped before it ends, the run leaves the best board so far at the output')
    check('2. before it begins the run says so, how long the first one took and what this one may, on the console and in the row', 'AUTOROUTE: ' + words + '\n' in w.said
          and w.rows[0]['result'] == words and w.rows[0]['first_seconds'] == 640, (w.said, w.rows[0]))
    check("2. ...the first one's board stands at the output by then", w.stands.given[0] == (1, 'a.kicad_pcb', False), w.stands.given)
    check('2. ...and where its board is whole the first chain ends there, which its steps not run yet say', w.whole is True and w.turned['without']['so_far'] is True
          and w.turned['without']['seconds'] == 640 and ', before any finer size: 1 open' in w.lines[0], (w.whole, w.turned, w.lines))
    w = run_of(routed(['A']), good, {'buses': [], 'not_taken': []})
    check('2. a net is open and the board has no bus: not run, and nothing is said of it at the end', (w.whose, w.ran, w.rows[-1]['state'], w.rows[-1]['reason'], w.lines) == ('first', False, 'skipped', AP.NO_BUS, []), (w.rows, w.lines))
    w = run_of(routed(['A']), good, {'buses': [{'nets': 9}], 'missing': 'the bus step needs ortools: not installed'})
    check('2. ...it has one, but OR-Tools is not there: not run, and the last lines say what is missing', (w.whose, w.ran) == ('first', False) and len(w.lines) == 1
          and 'the one with the bus step gave no board: the bus step needs ortools' in w.lines[0] and '(A)' in w.lines[0], (w.rows, w.lines))
    w = run_of(routed(note='no route pass finished', open_=['A']), good, finer=False)
    check('2. no route pass of the first one finished: its board says nothing of what the bus step could close', (w.whose, w.ran, w.rows[-1]['state']) == ('first', False, 'skipped'), w.rows)

    for what, one, two, want, why in (
            ('fewer nets open, though more violations', routed(['A', 'B']), routed(['A'], drc=3), 'second', 'fewer nets open'),
            ('more nets open', routed(['A']), routed(['A', 'B']), 'first', 'fewer nets open'),
            ('a net KiCad alone finds open counts', routed(['A']), routed([], links={'K': 1, 'L': 1}), 'first', 'fewer nets open'),
            ('none open, but violations', routed(['A']), routed([], drc=1), 'second', 'fewer nets open'),
            ('as many open, fewer violations', routed(['A'], drc=2), routed(['B'], drc=1), 'second', 'fewer violations'),
            ('as many of both, fewer joins lacking', routed(['A'], joins=9), routed(['A'], joins=1), 'second', 'fewer joins lacking'),
            ('a level, and less copper by a via', routed(['A'], copper=(10, 100)), routed(['A'], copper=(9, 107)), 'second', 'as good, with less copper'),
            ('...and more by a via', routed(['A'], copper=(10, 100)), routed(['A'], copper=(11, 93)), 'first', 'as good, with less copper'),
            ('a level in all: the first', routed(['A']), routed(['A']), 'first', 'the other is no better')):
        w = run_of(one, two)
        check(f'3. {what}: the {want} ships', (w.whose, w.ran, w.turned['why'], w.turned['ships'], w.whole) == (want, True, why, {'first': 'without', 'second': 'with'}[want], False), (w.whose, w.whole, w.turned))
        check('3. ...the first chain went on, and the last line says which and why', w.rows[-1]['result'].endswith('the first chain goes on with its finer sizes') and len(w.lines) == 2
              and w.lines[1] == f"the board of the chain {'with' if want == 'second' else 'without'} the bus step ships: {why}" and w.why == [w.lines[1]], (w.rows, w.lines))
        check("3. ...its board was given to the output path as a finished one, after the first one's as it stood", w.stands.given == [(one.rank()['open'], one.final, False), (two.rank()['open'], two.final, True)], w.stands.given)
    w = run_of(routed(['A']), routed(['B']), end=routed())
    check('3. the second is not whole, the first goes on and joins every net: it ships, and the two finished boards are what is told', (w.whose, w.turned['without']['open'], 'so_far' in w.turned['without'])
          == ('first', 0, False), w.turned)
    for what, two, said in (('its bus step was not kept', routed(final=None, no_buses='it laid no copper on U1'), 'its bus step was not kept: it laid no copper on U1'),
                            ('no route pass of it finished', routed(note='no route pass finished'), 'no route pass of it finished')):
        w = run_of(routed(['A']), two)
        check(f'3. {what}: the first ships, and the run says so', (w.whose, w.ran, w.whole, w.rows[-1]['state'], w.rows[-1]['result']) == ('first', True, False, 'done', w.turned['not_run'])
              and len(w.lines) == 1 and said in w.lines[0] and 'with' not in w.turned, (w.rows, w.lines))
    w = run_of(routed(['A']), KeyError('x'))
    check('3. it ended with an error: the first ships all the same, and the run says so', (w.whose, w.ran, w.whole, w.rows[-1]['state']) == ('first', True, False, 'failed') and len(w.lines) == 1
          and "it ended with an error, KeyError: 'x'" in w.lines[0] and any("KeyError: 'x'" in ln for ln in w.rows[-1]['error_tail']), (w.rows, w.lines))

    # ---- 4
    class Scripted(AP.Chain):
        ran = []

        def run(self, kind, args, tag, parent=None, hold=False, fewer=None, anew=False):
            self.ran.append((kind, tag))
            self.started.add(tag)
            self.steps.append({'tag': tag, 'tool': kind, 'ok': True})
            return (os.path.join(TMP, tag), {}, {}) if kind != 'bus' or KEPT else (None, None, None)

        def grade(self, board, before=None):
            return {'open': 0, 'open_nets': [], 'drc': 0, 'joins': 0}

    a = dict(planes=[('GND', 'In1.Cu')], layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], parts=[('U1', 'bga', 0.8)], pair_nets=[], grid=0.1, power_nets=[], power_widths={}, switch_nodes=[], grounds=[],
             layer_costs=[1.0, 3.0, 3.0, 1.0], congested=False, n_nets=9, clearance=0.1, track=0.127, via=0.45, drill=0.2, fine_via=0.25, fine_drill=0.15, pair_gap=0.1, pair_width=0.1, plane_nets=['GND'],
             globs={}, bus={'buses': [{'src': 'U1', 'dest': 'U2', 'nets': 9}], 'arrays': ['U1'], 'via': 0.45, 'drill': 0.2, 'missing': None})
    real = AP.Chain, AP.bus_handoff, AP.bus_shortfalls, AP.route_passes, AP.bus_chain_env
    AP.Chain, AP.bus_shortfalls, AP.bus_chain_env = Scripted, lambda *_a: ([], [], []), lambda: {}
    AP.bus_handoff = lambda *_a: {'served': ['U1'], 'nets': [], 'names': [], 'balls': {}, 'teeth': {}, 'before': BOARD}
    AP.route_passes = lambda ch, *_a, **_k: Scripted.ran.append(('route', 'route')) or (ch, 'routed', {'open': 0, 'drc': 0})
    try:
        for KEPT, row in ((False, 'with_bus'), (True, 'with_bus'), (False, None)):
            Scripted.ran = []
            SAID.clear()
            with contextlib.redirect_stdout(io.StringIO()):
                ch, final, _g = AP.run_plan(BOARD, None, dict(a), TMP, row=row)
            its = [t for _k, t in Scripted.ran]
            if row and not KEPT:
                check('4. a second chain whose bus step is not kept ends there: no fan-out, nothing routed, and it says why', its == ['planes', 'bus'] and final is None and ch.no_buses == 'the bus step failed', (its, final, ch.no_buses))
            elif row:
                check('4. ...one whose bus step is kept goes on', its[:2] == ['planes', 'bus'] and its[-1] == 'route' and final == 'routed' and ch.no_buses is None, its)
                tags = {ev['tag'] for what, ev in SAID}
                check('4. ...its decisions under its row', tags and all(t.startswith('with_bus:') for t in tags), tags)
            else:
                check('4. a first chain goes on without it, as ever', 'fanout_U1' in ' '.join(its) and its[-1] == 'route' and ch.no_buses is None, its)
        KEPT, Scripted.ran = False, []
        SAID.clear()
        plan = AP.plan_steps(a)
        with contextlib.redirect_stdout(io.StringIO()):
            r = AP.whole_chain(types.SimpleNamespace(finish=False, effort_factor=2.0, keep_placement=False, given=None), dict(a), plan, BOARD, None, TMP, row='with_bus')
        its = {ev['tag']: ev['reason'] for what, ev in SAID if what == 'AUTOROUTE_STEP' and ev['state'] == 'skipped'}
        check('4. ...and it ships nothing, no last step is run, and each step it had planned is said to be skipped, and why', r.final is None and [t for _k, t in Scripted.ran] == ['planes', 'bus']
              and list(its) == [f"with_bus:{p['tag']}" for p in plan['steps'] if p['tag'] not in ('planes', 'bus')] and set(its.values()) == {'its bus step was not kept'}, (r.final, Scripted.ran, its))
    finally:
        AP.Chain, AP.bus_handoff, AP.bus_shortfalls, AP.route_passes, AP.bus_chain_env = real
    two, one = Told(), Told()
    two.under = 'with_bus'
    got = [AP.under(two, {'tag': 'route', 'parent': None}), AP.under(two, {'tag': 'fanout_U1_r2', 'parent': 'fanout_U1'}), AP.under(two, {'tag': 'route', 'why': ''}), AP.under(one, {'tag': 'route', 'parent': None})]
    check('4. a step of a second chain is named by its row, one of its own rows under that; a step of the first as it is',
          [(g['tag'], g.get('parent', '-')) for g in got] == [('with_bus:route', 'with_bus'), ('with_bus:fanout_U1_r2', 'with_bus:fanout_U1'), ('with_bus:route', '-'), ('route', None)], got)

    # ---- 5
    class Passes(AP.ChainEvents):
        """a chain whose route passes come to so many nets open, one after the other"""
        ended = False

        def __init__(self, opens, whole=None):
            self.steps, self.cur, self.last_iterations, self.opens, self.did = [], 'start', 10, list(opens), []
            self.buses = self
            self.whole, self.a, self.plan, self.work, self.stands = whole, {}, {}, TMP, Stands()

        def run(self, kind, args, tag, parent=None, hold=False, fewer=None, anew=False):
            self.did.append(tag)
            self.started.add(tag)
            self.steps.append({'tag': tag})
            return tag, {}, {}

        def accept(self, out):
            self.cur = out

        def grade(self, board, before=None):
            n = self.opens.pop(0)
            return {'open': n, 'open_nets': [f'N{i}' for i in range(n)], 'drc': 0, 'joins': n}

        def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
            return {'way': [], 'without': [], 'ground': {}}

        def turn(self, first, finer=False):
            if any(d.startswith('turned') for d in self.did):        # (once a run, as WithTheBuses: 2)
                return False
            self.did.append(f"turned with {first.grade['open']} open on {first.final}")
            self.over = 'the chain with the bus step has joined every net' if self.whole else None
            return self.whole
    a = dict(layers=['F.Cu', 'B.Cu'], layer_costs=[1.0, 1.5], clearance=0.127, track=0.127, via=0.45, drill=0.2, fine_via=0.25, fine_drill=0.15, grid=0.1, power_nets=[], globs={}, congested=False, pair_nets=[],
             size_rungs=[dict(name='standard', clearance=0.127, track=0.127), dict(name='floor', clearance=0.09, track=0.1)])
    for what, opens, whole, rungs, want in (
            ('with nets open after the first sizes it is asked there, and with a whole board no pass follows', [5, 4], True, 2, ['route', 'route_p2', 'turned with 4 open on route_p2']),
            ('...with one that is not the finer passes follow', [5, 4, 3, 3], False, 2, ['route', 'route_p2', 'turned with 4 open on route_p2', 'route_floor', 'route_floor_p2']),
            ('with every net joined it is not asked', [5, 0], True, 2, ['route', 'route_p2']),
            ('with no finer size it is asked before the last passes', [5, 4], True, 1, ['route', 'route_p2', 'turned with 4 open on route_p2'])):
        ch = Passes(opens, whole)
        with contextlib.redirect_stdout(io.StringIO()):
            _ch, best, g = AP.route_passes(ch, dict(a, size_rungs=a['size_rungs'][-rungs:]), a['layers'], ['1', '1.5'], effort_factor=100.0)
        did = [d for i, d in enumerate(ch.did) if d not in ch.did[:i]]
        check(f'5. {what}', did == want and best == ('route_floor' if opens[-1] == 3 else 'route_p2') and (not whole or not opens[-1] or ch.over), (ch.did, best))
AP.emit = REAL


# ---- 6
def run(first, second, *flags, then=None, sees=None, array=False, too=True):
    """(exit code, what the run prints) of main() on a board of which the chain without the bus step has joined the nets FIRST when its passes at the first sizes are done, and THEN at its end where
    it goes on, the one with it SECOND; SEES gets what stands at the output path while that one runs. ARRAY: the board has a ball array, for the plan. TOO: --bus-step-too beside FLAGS"""
    with tempfile.TemporaryDirectory() as tmp:
        src, out = write(os.path.join(tmp, 'b.kicad_pcb'), []), os.path.join(tmp, 'o.kicad_pcb')

        def chain(args, a, plan, src, out, work, row=None, stands=None, buses=None):
            ch = AP.Chain(src, work, clearance=0.1, baseline=src)
            ch.under, ch.stands, ch.buses = row, stands, buses
            r = AP.Routed(ch, a, plan, work, write(os.path.join(work, 'step01_route.kicad_pcb'), second if row else first))
            ch.steps.append({'tag': 'route', 'tool': 'route', 'ok': True, 'log': 'step01_route.log'})
            r.grade = ch.grade(r.final)
            if stands:
                stands.takes(ch, r.grade, r.final, finished=not buses or not r.grade['open'])
            if row and sees is not None:
                sees.append(tracks_of(out) + ['via'] * ('(via ' in open(out, encoding='utf-8').read()))
            if buses and r.grade['open'] and not buses.turn(r, finer=True) and then is not None:
                r.final, r.grade = write(r.final, then), None
                r.grade = ch.grade(r.final)
            r.record()
            return r
        real, plan_steps = (AP.whole_chain, AP.bus_census, sys.argv), AP.plan_steps
        if array:
            AP.plan_steps = lambda *a, bus_step_too=False, **k: (lambda q: dict(q, steps=q['steps'] + [{'tag': 'with_bus', 'tool': 'chain'}] * bus_step_too))(plan_steps(*a, bus_step_too=bus_step_too, **k))
        AP.whole_chain, sys.argv = chain, ['autoroute.py', src, out, *flags, *['--bus-step-too'] * too]
        AP.bus_census = lambda *_a, **_k: {'buses': [{'src': 'P0', 'dest': 'P1', 'nets': 2}], 'not_taken': [], 'arrays': ['P0'], 'via': 0.45, 'drill': 0.2, 'missing': None, 'error': None}
        said = io.StringIO()
        try:
            with contextlib.redirect_stdout(said):
                rc = AP.main()
        finally:
            (AP.whole_chain, AP.bus_census, sys.argv), AP.plan_steps = real, plan_steps
        with open(os.path.join(out + '.autoroute', 'plan.json'), encoding='utf-8') as f:
            where = json.load(f).get('ships')
        return rc, said.getvalue(), tracks_of(out), dict(json.loads(re.search(r'^AUTOROUTE_SUMMARY: (\{.*\})$', said.getvalue(), re.M).group(1)), recorded=where)


meanwhile = []
rc, said, tracks, s = run(['A'], ['A', 'B'], sees=meanwhile)
last = [ln for ln in said.splitlines() if ln.startswith('AUTOROUTE: ')][-2:]
check('6. the first chain leaves a net open, the second none: the board written is the second one\'s', rc == 0 and tracks == ['1', '2'], (rc, tracks))
check('6. ...the summary names it, and tells of both', (s['open'], s['final_tag'], s['final_step']) == (0, 'with_bus:route', 'with_bus/step01_route.kicad_pcb') and s['chains']['ships'] == 'with'
      and (s['chains']['without']['open_nets'], s['chains']['with']['open_nets']) == (['B'], []) and s['chains']['open'] == ['B'] and s['recorded'] == 'with_bus',
      {k: s.get(k) for k in ('open', 'final_tag', 'final_step', 'chains', 'recorded')})
check('6. ...the last lines say what each came to, which ships and why', last[0].startswith('AUTOROUTE: two chains were run, for the first had 1 net(s) open that another may join (B). '
                                                                                         'Without the bus step, before any finer size: 1 open, 0 DRC')
      and last[1] == 'AUTOROUTE: the board of the chain with the bus step ships: fewer nets open', last)
meanwhile = []
rc, said, tracks, s = run(['A'], [], sees=meanwhile)
check('6. while the second chain runs the first one\'s board stands at the output, and a worse one does not take its place', meanwhile == [['1']], meanwhile)
check('6. the second leaves more open: the first one\'s board is written, and the lines say so', rc == 0 and tracks == ['1'] and (s['final_tag'], s['chains']['ships'], s['recorded']) == ('route', 'without', None)
      and 'AUTOROUTE: the board of the chain without the bus step ships: fewer nets open' in said, (tracks, s.get('chains')))
rc, said, tracks, s = run([], ['A'], then=['A', 'B'])
check('6. neither joins all at the first sizes, the first does with its finer ones: its board is written', rc == 0 and tracks == ['1', '2'] and s['final_tag'] == 'route' and s['chains']['without']['open'] == 0, (tracks, s.get('chains')))
for flags in ((), ('--no-bus-step',), ('--bus-step',)):
    rc, said, tracks, s = run(['A'], ['A', 'B'], *flags, array=True, too=False)
    check(f"6. with {flags[0] if flags else 'no flag'} there is one chain, whatever it leaves open", tracks == ['1'] and 'chains' not in s and 'two chains' not in said, (tracks, s.get('chains')))
meanwhile = []
rc, said, tracks, s = run(['A', 'B', 'via'], ['A', 'B'], array=True, sees=meanwhile)
last = [ln for ln in said.splitlines() if ln.startswith('AUTOROUTE: ')][-2:]
check('6. every net joined on a board with a bus: the second chain runs too, the first one\'s board at the output meanwhile, and the one with a via less ships', rc == 0 and meanwhile == [['1', '2', 'via']]
      and (s['open'], s['final_tag'], s['recorded'], s['chains']['open'], s['chains']['without']['vias'], s['chains']['with']['vias']) == (0, 'with_bus:route', 'with_bus', [], 1, 0)
      and last[0].startswith('AUTOROUTE: two chains were run, for the board has a bus. Without the bus step: 0 open, 0 DRC, 1 vias')
      and last[1] == 'AUTOROUTE: the board of the chain with the bus step ships: as good, with less copper', (meanwhile, {k: s.get(k) for k in ('final_tag', 'chains', 'recorded')}, last))
for second, why in ((['A', 'B', 'via'], 'the other is no better'), (['A'], 'fewer nets open')):
    meanwhile = []
    rc, said, tracks, s = run(['A', 'B', 'via'], second, array=True, sees=meanwhile)
    check(f'6. ...{why}: the first one\'s board ships', tracks == ['1', '2'] and (s['final_tag'], s['recorded'], s['chains']['why']) == ('route', None, why) and meanwhile == [['1', '2', 'via']], (tracks, s.get('chains'), meanwhile))
rc, said, tracks, s = run(['A', 'B'], [])
check('6. every net joined on a board without a ball array: one chain, and not a word of a second', tracks == ['1', '2'] and 'chains' not in s and 'bus' not in said.split('AUTOROUTE_PLAN')[1].split('\n', 1)[1].split('AUTOROUTE_SUMMARY')[0], said[-800:])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
