#!/usr/bin/env python3
"""THE AUTOROUTER TURNS TO THE BUS STEP BY ITSELF: where its chain leaves a net open that can be routed and the board has a bus, the whole chain runs once
more with the bus step, and the better board of the two ships (autoroute.chain_with_the_buses).

  python3 tests/test_autoroute_turns_to_the_bus_step.py

The step takes minutes and most boards have no need of it, so the chain without it runs first and alone where that joins every net. With --bus-step it runs from
the start, with --no-bus-step never.

1. the plan: with neither flag its last row is the second chain, an optional one, on a board with a ball array; none with either flag, with --finish, with
   --keep-placement (the bus step moves parts), nor on a board without such an array, nor in the chain on from a bus step's own board
   (awx/chain_after_bus.py).
2. when it runs, with scripted chains: not where every net is joined, nor where those open are none any route can join (`as_drawn`), or have no way on the board
   as it came; one that only the first chain's own copper shuts in (`no_way`) is asked about again there, and counts; so do one with a ball of an array, whose way
   out is a fan-out's, and one that KiCad alone finds open.
   Not where the step finds no bus, or lacks OR-Tools: the run says what it lacks.
3. which board ships: the one with fewer nets open, then fewer violations, then fewer joins lacking; on a level the one with less copper, a via counted as the
   router counts it; on a level still the first. A second chain whose bus step was not kept, none of whose route passes finished, or that ended with an error,
   does not, and the run says so.
4. run_plan of a second chain ends at a bus step that is not kept: no fan-out, no route step, and what it had planned is said to be skipped, and why. A kept
   one goes on. Its steps' events stand under its row, which starts with what the chain means to run.
5. the whole run (main) with two scripted chains on a small board: the board written is the second one's, the summary names it, tells of both, and the last
   lines say which ships and why.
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


its = {how: rows(ARRAY, *how) for how in ((), ('--bus-step',), ('--no-bus-step',), ('--finish',), ('--keep-placement',))}
check('1. with neither flag the last row is the second chain, an optional one', its[()][-1] == ('with_bus', 'chain', True) and not any(t == 'bus' for t, *_r in its[()]), its[()])
check('1. with either flag, --finish or --keep-placement there is none', [how for how, r in its.items() if how and any(t == 'with_bus' for t, *_r in r)] == [], its)
check('1. nor on a board without a ball array', not any(t == 'with_bus' for t, *_r in rows(NO_ARRAY)))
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
SAID, BEGAN, STOOD, REAL = [], [], [], AP.emit
AP.emit = lambda what, ev: SAID.append((what, dict(ev)))


class Told(AP.ChainEvents):
    def __init__(self, ways=None, never=()):
        self.steps, self.n, self.never, self.asked = [], 3, never, []
        self.asked_ways.update(ways or {})

    def no_way_on(self, board, nets, sizes):
        self.asked.append((board, nets, sizes))
        return {n: 'shut in by the board' for n in nets if n in self.never}


SIZES = dict(track=0.127, clearance=0.1, via=0.45, drill=0.2, grid=0.1)


def routed(open_=(), drc=0, joins=None, links=None, drawn=(), ways=None, never=(), copper=(10, 100.0), note=None, final='a.kicad_pcb', no_buses=None, arrays=()):
    """a finished chain, as whole_chain returns it. WAYS: what it said of the nets it found no way for, NEVER: those that have none on the board as it came"""
    grade = None if final is None else {'open': len(open_), 'open_nets': list(open_), 'drc': drc, 'joins': len(open_) if joins is None else joins, 'as_drawn': {'nets': dict.fromkeys(drawn, 'x')}}
    r = AP.Routed(Told(ways, never), dict(SIZES, parts=[(ref, 'bga', 0.8) for ref in arrays]), {'steps': [{'tag': 'with_bus'}]}, TMP, final, grade)
    r.links, r.note, r.ch.no_buses, r.copper = links, note, no_buses, lambda: copper
    return r


def turned(first, second=None, bus=None):
    """(whose board ships, whether a second chain ran, the row's last event, the closing lines) of a run"""
    SAID.clear()
    ran, said, given = [], io.StringIO(), []
    work = tempfile.mkdtemp(dir=TMP)
    first.work = work
    real = AP.whole_chain, AP.read_board, AP.plan_steps
    def chain(args, a, plan, src, out, work, row=None, stands=None):
        ran.append((src, work, row))
        STOOD[:] = given                # (what stands at the output path when the second chain begins)
        if isinstance(second, Exception):
            raise second
        return second
    AP.whole_chain = chain
    AP.read_board = lambda args, board, how: {'bus': {'buses': [{'src': 'U1', 'dest': 'U2'}]} if bus is None else bus} if how else {}
    AP.plan_steps = lambda *_a, **_k: {'steps': [{'tag': 'planes'}, {'tag': 'bus'}]}
    try:
        with contextlib.redirect_stdout(said), contextlib.redirect_stderr(io.StringIO()):
            got = AP.chain_with_the_buses(types.SimpleNamespace(effort_factor=2.0, keep_placement=False), first, BOARD,
                                          types.SimpleNamespace(path=None, takes=lambda _ch, g, board, finished=False: given.append((g['open'], board, finished))))
    finally:
        AP.whole_chain, AP.read_board, AP.plan_steps = real
    if ran:
        assert ran[0] == (os.path.join(work, 'with_bus', 'input.kicad_pcb'), os.path.join(work, 'with_bus'), 'with_bus') and os.path.isfile(ran[0][0])
    row = [ev for what, ev in SAID if what == 'AUTOROUTE_STEP' and ev['tag'] == 'with_bus']
    if ran:
        assert [p['tag'] for p in row[0]['steps']] == ['with_bus:planes', 'with_bus:bus'] and row[0]['state'] == 'running', row
        BEGAN[:] = row[0], said.getvalue()
    return 'second' if got is second and second is not None else 'first', bool(ran), row[-1] if row else {}, AP.said_of_two(first.turned) if first.turned else []


NETS = ['', 'A', 'B']


def write(path, joined):
    """two nets of two pads each, P0 and P1, P2 and P3; those of JOINED have a track"""
    pads = [(n, x, 5 * i) for i, n in enumerate(NETS) if n for x in (3, 17)]
    parts = ''.join(f'''\t(footprint "t:p{k}" (layer "F.Cu") (uuid "00000000-0000-0000-0001-{k:012d}") (at {x} {y})
\t\t(property "Reference" "P{k}" (at 0 0 0) (layer "F.SilkS")) (attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net {NETS.index(n)} "{n}")))\n''' for k, (n, x, y) in enumerate(pads))
    tracks = ''.join(f'\t(segment (start 3 {5 * NETS.index(n)}) (end 17 {5 * NETS.index(n)}) (width 0.2) (layer "F.Cu") (net {NETS.index(n)}) (uuid "00000000-0000-0000-0002-{NETS.index(n):012d}"))\n' for n in joined)
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS)) + '\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "00000000-0000-0000-0003-000000000001"))\n'
                + parts + tracks + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}]}}, f)
    return path


with tempfile.TemporaryDirectory() as TMP:
    BOARD = write(os.path.join(TMP, 'b.kicad_pcb'), [])
    good = routed()
    for what, first in (('every net is joined', routed()), ('what is open no route can join as the board is drawn', routed(links={'D': 1}, drawn=['D'])),
                        ('what is open has no way on the board as it came', routed(['W'], ways={'W': 'shut in'}, never=['W']))):
        who, ran, row, lines = turned(first, good)
        check(f'2. {what}: no second chain, and its row says so', (who, ran, row.get('state'), lines) == ('first', False, 'skipped', []) and 'may join' in row['reason'], (who, ran, row, lines))
    check('2. ...that is asked of the board as it came, at the finest sizes of the route step, and only of the nets this chain found no way for', first.ch.asked == [(BOARD, ['W'], SIZES)], first.ch.asked)
    for what, first in (('a net is open', routed(['A', 'W'], ways={'W': 'shut in', 'A': None}, never=['W'])), ('KiCad alone finds one open', routed(links={'K': 2})),
                        ('one is shut in by the copper of the first chain alone', routed(['P'], ways={'P': 'walled in by Q (protected)'})),
                        ('one with a ball of an array is shut in, whose way out is a fan-out\'s', routed(['A'], ways={'A': 'walled in'}, never=['A'], arrays=['P0']))):
        who, ran, row, lines = turned(first, good)
        check(f'2. {what}: the second chain runs, from the board as it came', (who, ran, row.get('state'), row.get('kept')) == ('second', True, 'done', True), (who, ran, row, lines))
    long_one = routed(['A'])
    long_one.seconds = 883.0
    turned(long_one, good)
    words = 'the whole chain begins once more, now with the bus step (U1 -> U2). The first one took 15 minutes; this one takes about as long, and up to an hour more on a large board. Stopped before it ends, the run leaves the best board so far at the output'
    check('2. before it begins the run says so, and how long the first one took, on the console and in the row', 'AUTOROUTE: ' + words + '\n' in BEGAN[1] and (BEGAN[0]['result'], BEGAN[0]['first_seconds']) == (words, 883.0), BEGAN)
    check("2. ...and that one's finished board stands at the output by then", STOOD == [(1, 'a.kicad_pcb', True)], STOOD)
    who, ran, row, lines = turned(routed(['A']), good, {'buses': [], 'not_taken': []})
    check('2. a net is open and the board has no bus: not run, and nothing is said of it at the end', (who, ran, row['state'], row['reason'], lines) == ('first', False, 'skipped', AP.NO_BUS, []), (row, lines))
    who, ran, row, lines = turned(routed(['A']), good, {'buses': [{}], 'missing': 'the bus step needs ortools: not installed'})
    check('2. ...it has one, but OR-Tools is not there: not run, and the last lines say what is missing', (who, ran) == ('first', False) and len(lines) == 1
          and 'the one with the bus step gave no board: the bus step needs ortools' in lines[0] and '(A)' in lines[0], (row, lines))
    who, ran, row, lines = turned(routed(note='no route pass finished', open_=['A']), good)
    check('2. no route pass of the first one finished: its board says nothing of what the bus step could close', (who, ran, row['state']) == ('first', False, 'skipped'), row)

    for what, one, two, want, why in (
            ('fewer nets open, though more violations', routed(['A', 'B']), routed(['A'], drc=3), 'second', 'fewer nets open'),
            ('more nets open', routed(['A']), routed(['A', 'B']), 'first', 'fewer nets open'),
            ('a net KiCad alone finds open counts', routed(['A']), routed([], links={'K': 1, 'L': 1}), 'first', 'fewer nets open'),
            ('as many open, fewer violations', routed(['A'], drc=2), routed(['B'], drc=1), 'second', 'fewer violations'),
            ('as many of both, fewer joins lacking', routed(['A'], joins=9), routed(['A'], joins=1), 'second', 'fewer joins lacking'),
            ('a level, and less copper by a via', routed(['A'], copper=(10, 100)), routed(['A'], copper=(9, 107)), 'second', 'as good, with less copper'),
            ('...and more by a via', routed(['A'], copper=(10, 100)), routed(['A'], copper=(11, 93)), 'first', 'as good, with less copper'),
            ('a level in all: the first', routed(['A']), routed(['A']), 'first', 'the other is no better')):
        who, ran, row, lines = turned(one, two)
        check(f'3. {what}: the {want} ships', (who, ran, row['kept'], one.turned['why'], one.turned['ships']) == (want, True, want == 'second', why, {'first': 'without', 'second': 'with'}[want]), (who, row, one.turned))
        check('3. ...and the last line says which and why', len(lines) == 2 and lines[1] == f"the board of the chain {'with' if want == 'second' else 'without'} the bus step ships: {why}" and row['result'] == lines[1], lines)
    for what, two, said in (('its bus step was not kept', routed(final=None, no_buses='it laid no copper on U1'), 'its bus step was not kept: it laid no copper on U1'),
                            ('no route pass of it finished', routed(note='no route pass finished'), 'no route pass of it finished')):
        one = routed(['A'])
        who, ran, row, lines = turned(one, two)
        check(f'3. {what}: the first ships, and the run says so', (who, ran, row['state'], row['kept']) == ('first', True, 'done', False) and len(lines) == 1 and said in lines[0] and 'with' not in one.turned, lines)
    who, ran, row, lines = turned(routed(['A']), KeyError('x'))
    check('3. it ended with an error: the first ships all the same, and the run says so', (who, ran, row['state']) == ('first', True, 'failed') and len(lines) == 1
          and "it ended with an error, KeyError: 'x'" in lines[0] and any("KeyError: 'x'" in ln for ln in row['error_tail']), (row, lines))

    # ---- 4
    class Scripted(AP.Chain):
        ran = []

        def run(self, kind, args, tag, parent=None, hold=False, fewer=None):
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
AP.emit = REAL

# ---- 5
def run(first, second, *flags):
    """(exit code, what the run prints) of main() on a board of which the chain without the bus step joins the nets FIRST, the one with it SECOND"""
    with tempfile.TemporaryDirectory() as tmp:
        src, out = write(os.path.join(tmp, 'b.kicad_pcb'), []), os.path.join(tmp, 'o.kicad_pcb')

        def chain(args, a, plan, src, out, work, row=None, stands=None):
            ch = AP.Chain(src, work, clearance=0.1, baseline=src)
            ch.under = row
            r = AP.Routed(ch, a, plan, work, write(os.path.join(work, 'step01_route.kicad_pcb'), second if row else first))
            ch.steps.append({'tag': 'route', 'tool': 'route', 'ok': True, 'log': 'step01_route.log'})
            r.grade, r.links = ch.grade(r.final), None
            r.record()
            return r
        real = AP.whole_chain, AP.bus_census, sys.argv
        AP.whole_chain, sys.argv = chain, ['autoroute.py', src, out, *flags]
        AP.bus_census = lambda *_a, **_k: {'buses': [{'src': 'P0', 'dest': 'P1', 'nets': 2}], 'not_taken': [], 'arrays': ['P0'], 'via': 0.45, 'drill': 0.2, 'missing': None, 'error': None}
        said = io.StringIO()
        try:
            with contextlib.redirect_stdout(said):
                rc = AP.main()
        finally:
            AP.whole_chain, AP.bus_census, sys.argv = real
        with open(out, encoding='utf-8') as f:
            tracks = sorted(set(re.findall(r'\(segment .*?\(net (\d)\)', f.read())))
        with open(os.path.join(out + '.autoroute', 'plan.json'), encoding='utf-8') as f:
            where = json.load(f).get('ships')
        return rc, said.getvalue(), tracks, dict(json.loads(re.search(r'^AUTOROUTE_SUMMARY: (\{.*\})$', said.getvalue(), re.M).group(1)), recorded=where)


rc, said, tracks, s = run(['A'], ['A', 'B'])
last = [ln for ln in said.splitlines() if ln.startswith('AUTOROUTE: ')][-2:]
check('5. the first chain leaves a net open, the second none: the board written is the second one\'s', rc == 0 and tracks == ['1', '2'], (rc, tracks))
check('5. ...the summary names it, and tells of both', (s['open'], s['final_tag'], s['final_step']) == (0, 'with_bus:route', 'with_bus/step01_route.kicad_pcb') and s['chains']['ships'] == 'with'
      and (s['chains']['without']['open_nets'], s['chains']['with']['open_nets']) == (['B'], []) and s['chains']['open'] == ['B'] and s['recorded'] == 'with_bus',
      {k: s.get(k) for k in ('open', 'final_tag', 'final_step', 'chains', 'recorded')})
check('5. ...the last lines say what each came to, which ships and why', last[0].startswith('AUTOROUTE: two chains were run, for the first left 1 net(s) open that another may join (B). Without the bus step: 1 open, 0 DRC')
      and last[1] == 'AUTOROUTE: the board of the chain with the bus step ships: fewer nets open', last)
rc, said, tracks, s = run(['A'], [])
check('5. the second leaves more open: the first one\'s board is written, and the lines say so', rc == 0 and tracks == ['1'] and (s['final_tag'], s['chains']['ships'], s['recorded']) == ('route', 'without', None)
      and 'AUTOROUTE: the board of the chain without the bus step ships: fewer nets open' in said, (tracks, s.get('chains')))
for flags in (('--no-bus-step',), ('--bus-step',)):
    rc, said, tracks, s = run(['A'], ['A', 'B'], *flags)
    check(f'5. with {flags[0]} there is one chain, whatever it leaves open', tracks == ['1'] and 'chains' not in s and 'two chains' not in said, (tracks, s.get('chains')))
rc, said, tracks, s = run(['A', 'B'], [])
check('5. every net joined: one chain, and not a word of a second', tracks == ['1', '2'] and 'chains' not in s and 'bus' not in said.split('AUTOROUTE_PLAN')[1].split('\n', 1)[1].split('AUTOROUTE_SUMMARY')[0], said[-800:])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
