#!/usr/bin/env python3
"""autoroute.py's bus step: what it plans, how it decides, what follows it.

1. The plan, read off in-repo boards with no routing: a board with no ball
   array plans no bus step and its analysis carries no bus record; a board
   with a ball array and no bus records why each pair was not taken and plans
   no bus step; a board with a bus plans one `bus` row after the planes and
   before every fanout, at the fine via when one of its arrays is fine-pitch,
   and the fanouts of the arrays it serves become optional rows.
2. Without ortools (a stub package that will not import, first on the path,
   in a child) the plan still lists the bus row, says it will not run and how
   to install the library, and the arrays' fanouts are ordinary rows again.
3. `bus_step` with a scripted chain: not run without ortools; a failed step,
   a step that laid no copper on its arrays, one refused on the board it hands
   on (bus_shortfalls: a violation more than the board before it, a summary
   naming no bus) and one whose board ranks
   below the board before it are not kept and the chain stays on that board;
   any other step that ranks no lower is kept -- a bus of it that failed (its process exited non-zero, or it wrote no
   summary) is named and its nets left to the chain, the other buses kept, as the bus step's own chain keeps them;
   a net of its own (routed or
   put back, its bus's own summary) left open on that board, under its board
   name, is named in the decision (left_open), not refused; a bus's own grade
   line, written before the group's buses are merged, is not read; a ball it
   reads walled in is said; a net's length rules flagged on that board are not a violation of the step's (the chain
   without it tunes no length either), a copper violation beside them is. The command is the plan skill's: the step's
   default --rounds (routing_defaults.BUS_ROUNDS), --inproc, the chain's clearance ceiling and track, the bus's via;
   with --board-rules, bus_clearance's clearance and --escalation board, no ceiling.
3b. `bus_clearance` on a board with a wider net class (flat_hierarchy: Default 0.2, Wide 0.4, four nets in
   it): the chain's clearance without --board-rules; with it, the widest class of a net with a pad on the
   parts given (the ball arrays), and why -- a wider class with no net on them is not asked; a chain
   clearance above every class is kept.
4. `run_plan` with a scripted chain: after a kept bus step no fanout runs on
   a ball array it served, every other fanout excludes the nets it handed on
   protected, a four-sided package it served is fanned out for its other
   pins with the pairs' left out too, a pair it handed on is not given to
   route_diff, the decap step
   moves only the parts by the ball arrays the chain fanned out (--near; none
   when the bus step served them all, the step skipped), and every step
   after it prices the planes the plan forbids (the bus step's lanes cross
   them) and runs with the bus chain's settings (awx_settings.CHAIN_ENV,
   Chain.env: the bus step itself without them; a later route pass reads them
   through _later_args; a name the environment sets is kept), said as a
   decision; after a failed bus step every array is fanned out as usual, the
   decap step moves the parts by every array, the planes stay forbidden and no
   step runs with those settings. With planes in the plan, the poured board is
   handed to the spread (spread_pours), then to the reshape (seed_pours) and, after a kept bus step only, the
   planes are poured again round its copper (repour_after_bus, from the board
   the bus step was handed); a failed bus step pours nothing again.
5. `bus_handoff` on real board files: an array with a new track end on one of
   its pads is served, one without is not, and the nets protected after and
   not before are the ones handed on.
6. `bus_grade_fields` / `step_summary('bus', ...)` read route_bus's summary.
7. The bus step's AUTOROUTE_STEP events name its progress events file
   (`events`, route_bus's own <OUT stem>.bus/events.jsonl), a BUS_EVENTS this
   process was given or not; another step's name none.
8. The switch: rows 1 and 2 pass --bus-step. With --no-bus-step the bus board
   plans no bus step, its analysis carries no bus record and says the step is
   off, and every array's fanout is an ordinary row; with neither flag it
   plans the bus step exactly when routing_defaults.BUS_STEP is on.
9. --keep-placement with --bus-step: the bus step moves the parts by its
   arrays, so the bus record says it will not run and why, its row says NOT
   RUN, and every array's fanout is an ordinary row.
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

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
import routing_defaults                                      # noqa: E402
from run_utils import evidence                               # noqa: E402

SCRIPT = os.path.join(ROOT, 'py_router', 'autoroute.py')
NO_ARRAY = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')
ARRAY_NO_BUS = os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb')
BUS = os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb')
CLASSES = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def _plan(board, env=None, flags=('--bus-step',), analysis=None):
    """(AUTOROUTE_PLAN payload, the run's prose lines) of a --dry-run; the
    AUTOROUTE_ANALYSIS payload into ANALYSIS (a dict) when given."""
    with tempfile.TemporaryDirectory() as tmp:
        r = subprocess.run([sys.executable, '-X', 'utf8', SCRIPT, board,
                            os.path.join(tmp, 'out.kicad_pcb'), '--dry-run', *flags],
                           capture_output=True, text=True, timeout=600, env=env)
    if analysis is not None:
        analysis.update(next((json.loads(ln[len('AUTOROUTE_ANALYSIS: '):]) for ln in r.stdout.splitlines()
                              if ln.startswith('AUTOROUTE_ANALYSIS: ')), {}))
    expect(r.returncode == 0 and 'Traceback' not in r.stdout + r.stderr,
           f"--dry-run on {os.path.basename(board)} exits 0 (rc={r.returncode})")
    plan = next((json.loads(ln[len('AUTOROUTE_PLAN: '):]) for ln in r.stdout.splitlines()
                 if ln.startswith('AUTOROUTE_PLAN: ')), None)
    prose = [ln for ln in r.stdout.splitlines() if not ln.startswith('AUTOROUTE_')]
    return plan or {}, prose


def test_plan():
    print("the plan")
    p, _ = _plan(NO_ARRAY)
    expect('bus' not in p and all(r['tool'] != 'bus' for r in p.get('steps', [])),
           "no ball array: no bus record, no bus step")
    p, _ = _plan(ARRAY_NO_BUS)
    expect(p.get('bus', {}).get('buses') == [] and p['bus'].get('not_taken')
           and all(b.get('why') for b in p['bus']['not_taken']),
           "a ball array and no bus: the pairs not taken, each with why")
    expect(all(r['tool'] != 'bus' for r in p.get('steps', [])), "...and no bus step")
    p, _ = _plan(BUS)
    bus = p.get('bus', {})
    tags = [r['tag'] for r in p.get('steps', [])]
    expect([(b['src'], b['dest']) for b in bus.get('buses', [])] == [('U3', 'U4')]
           and bus.get('arrays') == ['U3', 'U4'],
           f"a bus board: the bus U3 -> U4, serving both arrays ({bus.get('buses')})")
    expect(tags[:2] == ['planes', 'bus'] and all(
        tags.index('bus') < i for i, t in enumerate(tags) if t.startswith('fanout_')),
        f"the bus step after the planes, before every fanout ({tags})")
    expect((bus.get('via'), bus.get('drill')) == (p['rules']['fine_via'], p['rules']['fine_drill']),
           "the fine via: one of its arrays is at 0.65 mm or finer")
    row = {r['tag']: r for r in p['steps']}
    expect('EXPERIMENTAL' in row['bus']['why'], "its row says it is experimental")
    expect(row['fanout_U3']['optional'] and row['fanout_U4']['optional']
           and not row['fanout_U1']['optional'],
           "the served arrays' fanouts are optional rows, the others are not")


def test_no_ortools():
    print("without ortools")
    with tempfile.TemporaryDirectory() as stub:
        os.makedirs(os.path.join(stub, 'ortools'))
        with open(os.path.join(stub, 'ortools', '__init__.py'), 'w') as fh:
            fh.write("raise ImportError('No module named ortools (hidden by the test)')\n")
        env = dict(os.environ, PYTHONPATH=stub + os.pathsep + os.environ.get('PYTHONPATH', ''))
        p, prose = _plan(BUS, env)
    row = {r['tag']: r for r in p.get('steps', [])}
    missing = (p.get('bus') or {}).get('missing') or ''
    expect('ortools' in missing and 'pip install' in missing,
           f"the plan's bus record names ortools and how to install it ({missing!r})")
    expect('NOT RUN' in row.get('bus', {}).get('why', '') and 'pip install' in row['bus']['why'],
           "the bus row says it will not run, and how to install the library")
    expect(not row.get('fanout_U3', {}).get('optional', True),
           "the arrays' fanouts are ordinary rows")
    expect(any('ortools' in ln for ln in prose), "the run says so in its prose too")


def test_switch():
    print("the switch")
    a = {}
    p, _ = _plan(BUS, flags=('--no-bus-step',), analysis=a)
    row = {r['tag']: r for r in p.get('steps', [])}
    expect('bus' not in p and 'bus' not in row and a.get('bus_step') is False,
           "--no-bus-step: no bus record, no bus step, the analysis says the step is off")
    expect(row.get('fanout_U3') and not row['fanout_U3'].get('optional')
           and not row.get('fanout_U4', {}).get('optional', True),
           "...and the arrays' fanouts are ordinary rows")
    a = {}
    p, _ = _plan(BUS, flags=(), analysis=a)
    on = bool(routing_defaults.BUS_STEP)
    has = any(r['tool'] == 'bus' for r in p.get('steps', []))
    expect(has == on and a.get('bus_step') is on,
           f"neither flag: the bus step planned iff routing_defaults.BUS_STEP ({on}): planned {has}")


def test_keep_placement():
    print("--keep-placement")
    p, prose = _plan(BUS, flags=('--bus-step', '--keep-placement'))
    row = {r['tag']: r for r in p.get('steps', [])}
    missing = (p.get('bus') or {}).get('missing') or ''
    expect('--keep-placement' in missing and 'moves the parts' in missing,
           f"the bus record says the step will not run, and why ({missing!r})")
    expect('NOT RUN' in row.get('bus', {}).get('why', ''), "the bus row says it will not run")
    expect(row.get('fanout_U3') and not row['fanout_U3'].get('optional')
           and not row.get('fanout_U4', {}).get('optional', True),
           "...and the arrays' fanouts are ordinary rows")
    expect(any('--keep-placement' in ln for ln in prose), "the run says so in its prose too")


#: the bus's own summary (routed and put back, the bus step's own names), written where route_bus's summary points
BUS_NETS_JSON = os.path.join(tempfile.mkdtemp(prefix='bus_nets_'), 'U3-U4.summary.json')
with open(BUS_NETS_JSON, 'w', encoding='utf-8') as _f:
    json.dump({'routed': ['D0', 'D1'], 'refused': {'D2': 'no ends in the group\'s model'}}, _f)
#: route_bus's summary of one bus, its process ended (its BUS grade line as route_bus writes it, which the keep test
#: does not read: it is written before the group's buses are merged)
CLEAN_BUS = {'buses': [{'src': 'U3', 'dest': 'U4', 'exit': 0, 'summary': BUS_NETS_JSON,
                        'grade': 'BUS U3->U4 K=23 round=1 lanes=23/23 vias=10 open=0 | on the board: '
                                 'vias=10 connected=1 drc=0 (bus 0, board 0 vs 0 in) walled=0'}]}


def _bus_summary(grade=None, exit=0, summary=BUS_NETS_JSON):
    b = dict(CLEAN_BUS['buses'][0], exit=exit, summary=summary)
    if grade is not None:
        b['grade'] = grade
    return {'buses': [b]}


class Scripted(AP.ChainEvents):
    """Chain.run / grade / drc_nets / check_drc replaced by a script: a tag in
    FAIL produces no board, a fanout escapes 10 balls, GRADES maps a board to
    its grade."""

    def __init__(self, fail=(), grades=None, bus_summary=None):
        self.bus_summary = CLEAN_BUS if bus_summary is None else bus_summary
        self.cur = 'in'
        self.steps = []
        self.calls = []
        self.fail = set(fail)
        self.grades = grades or {}
        self.last_iterations = 100
        self.envs = []

    def run(self, kind, args, tag, parent=None, hold=False):
        self.end_step()
        self.calls.append((kind, tag, list(args)))
        self.envs.append((tag, dict(getattr(self, 'env', None) or {})))
        out = None if tag in self.fail else f'{tag}.kicad_pcb'
        s = ({'escaped': 10, 'failed': 0} if kind in ('bga', 'qfn')
             else self.bus_summary if kind == 'bus' else {})
        self.steps.append({'tag': tag, 'ok': bool(out), 'result': 'ran'})
        if hold and out:
            self.held = {'tag': tag, 'result': 'ran', '_index': len(self.steps) - 1}
        return out, s, {}

    def accept(self, out):
        if out:
            self.cur = out

    def grade(self, board):
        return self.grades.get(board, {'open': 0, 'drc': 0, 'open_nets': []})

    def drc_nets(self, board):
        return set()

    def check_drc(self, board):
        return {'violations': 0, 'items': []}


def _quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def _bus_a(**bus):
    return dict(clearance=0.09, track=0.1, bus=dict(
        {'buses': [{'src': 'U3', 'dest': 'U4', 'nets': 23, 'why': ''}], 'arrays': ['U3', 'U4'],
         'via': 0.25, 'drill': 0.15, 'missing': None, 'error': None}, **bus))


def test_bus_step():
    print("bus_step with a scripted chain")
    saved = AP.bus_handoff, AP._bus_net_key
    # (the board is a name in this script: a net's bus-step name is its own, a sheet's path dropped)
    AP._bus_net_key = lambda board: (lambda name: name.rsplit('/', 1)[-1])
    try:
        ch = Scripted()
        h = _quiet(AP.bus_step, ch, _bus_a(missing='the bus step needs ortools: not installed'))
        expect(h is None and not ch.calls and 'ortools' in ch.skipped.get('bus', ''),
               "without ortools: not run, skipped with why")

        ch = Scripted(fail={'bus'})
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is None and ch.cur == 'in' and ch.decisions[-1]['kept'] is False,
               "a failed step: not kept, the chain stays on the board before it")
        args = ch.calls[0][2]
        want = ['--rounds', str(AP.routing_defaults.BUS_ROUNDS), '--inproc', '--clearance-ceiling', '0.09', '--track-width', '0.1',
                '--fanout-track-width', '0.1', '--via-size', '0.25', '--via-drill', '0.15']
        expect(args[:2] == ['{IN}', '{OUT}'] and args[2:] == want,
               f"the command is the plan skill's bus step ({args})")

        AP.bus_handoff = lambda before, after, arrays, summary=None: {'served': [], 'nets': [], 'names': []}
        ch = Scripted()
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is None and ch.cur == 'in', "no copper on its arrays: not kept")

        AP.bus_handoff = lambda before, after, arrays, summary=None: {'served': ['U3', 'U4'], 'nets': ['D0'],
                                                        'names': ['D0']}
        ch = Scripted(grades={'in': {'open': 40, 'drc': 0}, 'bus.kicad_pcb': {'open': 41, 'drc': 0}})
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is None and ch.cur == 'in', "a board ranking below the one before it: not kept")
        g = CLEAN_BUS['buses'][0]['grade']
        before = {'open': 40, 'drc': 0, 'open_nets': ['D0', 'D1', 'D2', 'GND']}
        for after, summ, what in (
                ({'open': 20, 'drc': 1, 'open_nets': []}, None, '1 violation(s) more'),
                ({'open': 20, 'drc': 0, 'open_nets': []}, {'buses': []}, 'names no bus')):
            ch = Scripted(grades={'in': before, 'bus.kicad_pcb': after}, bus_summary=summ)
            h = _quiet(AP.bus_step, ch, _bus_a())
            why = ch.decisions[-1]['why']
            expect(h is None and ch.cur == 'in' and ch.decisions[-1]['kept'] is False
                   and 'refused on the board it hands on' in why and what in why,
                   f"ranks higher but refused on the board it hands on ({what}): not kept, said ({why[:110]})")
        # A BUS THAT FAILED -- its process exited non-zero, or it wrote no summary of its nets -- is said, not refused:
        # route_bus merges only the buses that ended, its nets are the chain's, and the other buses are kept
        for bad, what in ((dict(_bus_summary(g)['buses'][0], src='J3', dest='U7', exit=1), 'J3->U7 exited 1'),
                          (dict(_bus_summary(g)['buses'][0], src='J3', dest='U7', summary='/no/such.json'),
                           'J3->U7 wrote no summary of its nets')):
            two = {'buses': _bus_summary(g)['buses'] + [bad]}
            ch = Scripted(grades={'in': before, 'bus.kicad_pcb': {'open': 20, 'drc': 0, 'open_nets': []}},
                          bus_summary=two)
            h = _quiet(AP.bus_step, ch, _bus_a())
            d = ch.decisions[-1]
            expect(h is not None and ch.cur == 'bus.kicad_pcb' and d['kept'] is True and d.get('failed') == [what]
                   and what in d['why'] and "the other buses kept" in d['why'],
                   f"one bus of two failed ({what}): the step kept, the failed bus named and its nets the chain's "
                   f"({d.get('failed')})")
        # a net's LENGTH rules flagged on the board it hands on are no violation of the step's: the chain without it
        # tunes no length either (#2155) -- a copper violation beside them still refuses it
        ch = Scripted(grades={'in': before, 'bus.kicad_pcb': {'open': 20, 'drc': 7, 'open_nets': [],
                                                              'drc_by_type': {'length-out-of-range': 5,
                                                                              'skew-out-of-range': 2}}})
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is not None and ch.cur == 'bus.kicad_pcb',
               "only a net's length rules flagged on the board it hands on (7): kept")
        ch = Scripted(grades={'in': before, 'bus.kicad_pcb': {'open': 20, 'drc': 8, 'open_nets': [],
                                                              'drc_by_type': {'length-out-of-range': 7,
                                                                              'pad-via': 1}}})
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is None and '1 violation(s) more' in ch.decisions[-1]['why'],
               "...a copper violation beside them: refused, counted alone (1)")
        for opens, what in ((['/sheet/D1', 'GND'], '/sheet/D1'), (['D2'], 'D2')):
            ch = Scripted(grades={'in': before, 'bus.kicad_pcb': {'open': 20, 'drc': 0, 'open_nets': opens}})
            h = _quiet(AP.bus_step, ch, _bus_a())
            d = ch.decisions[-1]
            expect(h is not None and d['kept'] is True and d.get('left_open') == [what]
                   and 'left open for the route step' in d['why'] and what in d['why'],
                   f"a net of its own ({what}: routed, or put back) left open on the board it hands on: kept, "
                   f"named ({d.get('left_open')})")
        ch = Scripted(grades={'in': before, 'bus.kicad_pcb': {'open': 20, 'drc': 0, 'open_nets': ['GND', 'X9']}},
                      bus_summary=_bus_summary(g.replace('open=0', 'open=2')))
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is not None and ch.cur == 'bus.kicad_pcb',
               "a bus's own grade line says 2 open, the board handed on has none of its nets open (the step's "
               "repair joined them; a supply and another net open are the chain's): kept")
        ch = Scripted(bus_summary=_bus_summary(g.replace('walled=0', 'walled=9')))
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is not None and ch.cur == 'bus.kicad_pcb',
               "clean but for balls its own far grade reads walled in: kept")
        ch = Scripted(bus_summary={})
        h = _quiet(AP.bus_step, ch, _bus_a())
        expect(h is None and 'names no bus' in ch.decisions[-1]['why'],
               "a summary naming no bus: not kept")
        a = dict(_bus_a(clearance=0.4), board_rules=True)
        ch = Scripted()
        _quiet(AP.bus_step, ch, a)
        args = ch.calls[0][2]
        expect('--clearance-ceiling' not in args and args[args.index('--clearance') + 1] == '0.4'
               and args[args.index('--escalation') + 1] == 'board',
               f"--board-rules: the bus's clearance and the board's escalation, no ceiling ({args})")
    finally:
        AP.bus_handoff, AP._bus_net_key = saved


def test_bus_clearance():
    print("bus_clearance")
    from kicad_parser import parse_kicad_pcb
    from list_nets import net_clearance_map_by_id
    pcb = _quiet(parse_kicad_pcb, CLASSES)
    wide = set(net_clearance_map_by_id(CLASSES, {i: n.name for i, n in pcb.nets.items() if n.name}))
    on = sorted(r for r, fp in pcb.footprints.items() if any(p.net_id in wide for p in fp.pads))
    off = sorted(r for r, fp in pcb.footprints.items()
                 if fp.pads and not any(p.net_id in wide for p in fp.pads) and any(p.net_id for p in fp.pads))
    if not (on and off):
        raise SystemExit(f'BROKEN TEST: {CLASSES} has no part with a Wide net ({on}) or none without ({off[:3]})')
    expect(AP.bus_clearance(CLASSES, pcb, 0.2, False, on) == (0.2, None),
           "without --board-rules: the chain's clearance, a ceiling")
    c, why = AP.bus_clearance(CLASSES, pcb, 0.2, True, on[:1])
    expect(c == 0.4 and why and 'widest net class' in why,
           f"--board-rules: the widest class of a net on the arrays, and why ({c}, {why})")
    expect(AP.bus_clearance(CLASSES, pcb, 0.2, True, off[:3]) == (0.2, None),
           f"--board-rules: a wider class with no net on the arrays ({', '.join(off[:3])}) is not asked")
    expect(AP.bus_clearance(CLASSES, pcb, 0.5, True, on) == (0.5, None),
           "--board-rules, a chain clearance above every class: kept")


def test_run_plan():
    print("run_plan after the bus step, with a scripted chain")
    a = _quiet(AP.analyze, BUS, bus_step=True)
    planes = list(a['planes'])
    a['planes'] = []
    pair = a['pair_nets'][:2]
    saved = (AP.Chain, AP.bus_handoff, AP.route_passes, AP._bus_net_key)
    AP._bus_net_key = lambda board: (lambda name: name.rsplit('/', 1)[-1])
    made = []

    def chain(*args, **kw):
        made.append(Scripted(fail=made_fail))
        return made[-1]
    try:
        AP.Chain = chain
        handed = []
        AP.route_passes = lambda ch, a__, L_, costs_, *a_, **k_: (handed.append(list(costs_)), (ch, ch.cur, None))[1]
        names = sorted(set(a['globs']) | {'RAM_D13'})
        AP.bus_handoff = lambda before, after, arrays, summary=None: {
            'served': ['U3', 'U4'], 'nets': ['RAM_D13'] + pair, 'names': names}
        made_fail = set()
        _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
        ch = made[-1]
        tags = [t for _, t, _ in ch.calls]
        expect('bus' in tags and not any(t.startswith(('fanout_U3', 'fanout_U4')) for t in tags),
               f"no fanout of a served array ({tags})")
        expect('served' in ch.skipped.get('fanout_U3', ''), "...each skipped with why")
        fan = next(args for kind, t, args in ch.calls if t == 'fanout_U1')
        expect('!' + AP._glob('RAM_D13') in fan, "another fanout excludes a net the bus handed on")
        diff = next((args for kind, t, args in ch.calls if t == 'diffpairs'), [])
        sel = diff[diff.index('--nets') + 1:diff.index('--track-width')] if diff else []
        expect(sel and not {a['globs'][n] for n in pair} & set(sel)
               and len(sel) == len(a['pair_nets']) - 2,
               f"route_diff is not given the pair the bus handed on ({len(sel)} nets)")

        # the bus chain's settings: every step after a kept bus step runs with them, the bus step itself without
        want = AP.bus_chain_env()
        env_of = dict(ch.envs)
        expect(want and env_of.get('bus') == {} and env_of.get('fanout_U1') == want and env_of.get('diffpairs') == want,
               f"the steps after a kept bus step run with the bus chain's settings, the bus step without ({sorted(want)})")
        expect([d for d in ch.decisions if d['tag'] == 'bus_chain' and d['kept'] is True
                and d.get('env') == {k: v for k, v in want.items() if k not in os.environ}],
               "...said as a decision of the chain's, naming them")
        # the route passes after a rung's first read them as the environment's (_later_args), a set name kept
        later = AP._later_args(['--x'], want)
        expect('--rip-existing-nets' in later and later[later.index('--rip-existing-nets') + 1] == '*'
               and later[later.index('--max-iterations') + 1] == want['KICAD_AUTOROUTE_LATER_ITERATIONS'],
               f"a later route pass rips and searches as the bus chain's settings say ({later})")
        expect(AP._later_args(['--x'], {}) == ['--x'], "...and as given with none")
        real = saved[0].__new__(saved[0])          # (the real Chain: AP.Chain is the script here)
        real.env = dict(want)
        os.environ['KICAD_RESCUE_TRIES_BY_PARTS'] = '0'
        try:
            got = real.child_env()
        finally:
            del os.environ['KICAD_RESCUE_TRIES_BY_PARTS']
        expect(got.get('KICAD_PLAN_TOGETHER') == want['KICAD_PLAN_TOGETHER']
               and got.get('KICAD_RESCUE_TRIES_BY_PARTS') == '0',
               "a step's environment carries the chain's settings, one the environment sets kept as it is")

        # the planes: forbidden in the plan, priced in every step after a kept bus step
        def plane_costs(args):
            i = args.index('--layer-costs') + 1
            return args[i:i + len(a['layers'])]
        plan = [str(c) for c in a['layer_costs']]
        priced = [str(AP.PLANE_FALLBACK_COST) if float(c) < 0 else c for c in plan]
        expect(any(float(c) < 0 for c in plan), f"the plan forbids a plane ({plan})")
        expect(plane_costs(fan) == priced, f"a fanout after the buses prices the planes ({plane_costs(fan)})")
        expect(not diff or plane_costs(diff) == priced, "...the pair step too")
        expect(handed[-1] == priced, f"...and the route passes are handed the priced costs ({handed[-1]})")
        expect([d for d in ch.decisions if d['tag'] == 'planes' and d['kept'] is True
                and d.get('layer_costs') == priced], "...said as a decision of the chain's")
        # the decap step moves the parts by the arrays the CHAIN fanned out, none by the ones the bus step served:
        # their escapes run out beside them, judged with the parts where they stand
        decap = next((args for kind, t, args in ch.calls if t == 'decap'), None)
        fanned = [r for r, tool, _p in a['parts'] if tool == 'bga' and r not in ('U3', 'U4')]
        near = decap[decap.index('--near') + 1:] if decap and '--near' in decap else None
        expect(fanned and near == fanned,
               f"after a kept bus step the decap step names the arrays the chain fanned out ({near})")

        # every ball array served by the bus step: no decap step at all, said why
        bgas = [r for r, tool, _p in a['parts'] if tool == 'bga']
        AP.bus_handoff = lambda before, after, arrays, summary=None: {'served': bgas, 'nets': ['RAM_D13'] + pair, 'names': names}
        _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
        ch2 = made[-1]
        expect(not [t for _, t, _ in ch2.calls if t == 'decap']
               and 'served every ball array' in ch2.skipped.get('decap', ''),
               f"every ball array served: the decap step is skipped ({ch2.skipped.get('decap')!r})")
        # a four-sided package the bus step served: its lanes reach only the bus's pins, so the chain fans out its
        # other pins -- the nets the step handed on and every pair's left out (the pair step keeps a pair's two
        # pins side by side; the four-sided fanout splays each its own way)
        qfn = next(r for r, tool, _p in a['parts'] if tool == 'qfn')
        AP.bus_handoff = lambda before, after, arrays, summary=None: {
            'served': ['U3', 'U4', qfn], 'nets': ['RAM_D13'] + pair, 'names': names}
        _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
        ch3 = made[-1]
        fq = next((args for kind, t, args in ch3.calls if t == f'fanout_{qfn}'), None)
        others = [n for n in a['pair_nets'] if n not in pair]
        expect(fq is not None and f'fanout_{qfn}' not in ch3.skipped,
               f"a four-sided package the bus step served is fanned out ({qfn}: {ch3.skipped.get(f'fanout_{qfn}')!r})")
        expect(fq is not None and '!' + AP._glob('RAM_D13') in fq
               and all('!' + AP._glob(n) in fq for n in a['pair_nets']),
               "...its fanout leaving out the nets the step handed on and every pair's")
        fu1 = next(args for kind, t, args in ch3.calls if t == 'fanout_U1')
        expect(others and not any('!' + AP._glob(n) in fu1 for n in others),
               "...where a part the step did not serve keeps the pairs' pins")
        expect('served' in ch3.skipped.get('fanout_U3', ''), "...and a ball array it served is still not fanned out")
        AP.bus_handoff = lambda before, after, arrays, summary=None: {
            'served': ['U3', 'U4'], 'nets': ['RAM_D13'] + pair, 'names': names}

        made_fail = {'bus'}
        _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
        tags = [t for _, t, _ in made[-1].calls]
        expect('fanout_U3' in tags and 'fanout_U4' in tags,
               f"after a failed bus step every array is fanned out ({tags})")
        decap = next((args for kind, t, args in made[-1].calls if t == 'decap'), [])
        expect(decap and '--near' not in decap, "...and the decap step moves the parts by every array, as without one")
        expect(not any(e for _t, e in made[-1].envs) and not [d for d in made[-1].decisions if d['tag'] == 'bus_chain'],
               "...and no step runs with the bus chain's settings")
        fan = next(args for kind, t, args in made[-1].calls if t == 'fanout_U1')
        expect(plane_costs(fan) == plan and handed[-1] == plan
               and not [d for d in made[-1].decisions if d['tag'] == 'planes'],
               f"...and the planes stay forbidden, as planned ({plane_costs(fan)})")

        # the planes step fed by the bus step: the poured board handed to the reshape; poured again round the bus
        # step's copper after a kept bus step, from the board the step was handed, and not after a failed one
        fed = []
        saved_fed = (AP.spread_pours, AP.seed_pours, AP.repour_after_bus, AP.repour_after_ends, AP.pour_other_layers)
        others = []
        AP.pour_other_layers = lambda ch_, a_, pour_, tag, keep_copper=False: others.append((ch_.cur, keep_copper)) and None
        AP.spread_pours = lambda ch_, a_, out_, pour_: (fed.append(('spread', out_)), out_)[1]
        AP.seed_pours = lambda ch_, a_, out_, pour_, supply=None: (fed.append(('reshape', out_)), out_)[1]
        AP.repour_after_bus = lambda ch_, a_, pour_, pre_: fed.append(('again', pre_))
        AP.repour_after_ends = lambda ch_, a_, pour_, pre_: fed.append(('ends', ch_.cur, pre_))
        try:
            a['planes'] = planes
            expect(planes, f"the bus board plans planes ({planes})")
            made_fail = set()
            _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
            expect(fed == [('spread', 'planes.kicad_pcb'), ('reshape', 'planes.kicad_pcb'),
                           ('ends', 'planes.kicad_pcb', 'in'), ('again', 'planes.kicad_pcb')],
                   f"the poured board spread, then reshaped, poured again round the bus step's ends (from the board "
                   f"the planes were poured from) before it, and again after the kept bus step from the board it was "
                   f"handed ({fed})")
            fed.clear()
            made_fail = {'bus'}
            _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
            expect(fed == [('spread', 'planes.kicad_pcb'), ('reshape', 'planes.kicad_pcb'),
                           ('ends', 'planes.kicad_pcb', 'in')],
                   f"...and after a failed bus step nothing poured again ({fed})")
            # the layers no plane takes: poured after the fanouts and the caps, before the pairs -- round the bus step's
            # copper where there is some, none of it moved
            tags = [t_ for _k, t_, _a in made[-1].calls]
            expect([k for _b, k in others] == [True, False] and others[1][0] == 'decap.kicad_pcb'
                   and tags.index('decap') < tags.index('diffpairs'),
                   f"every other layer poured once the caps stand, a kept bus step's copper as it is ({others})")
            # a layer the planes step gives over to the rails is a plane to every step after it
            free = next(i for i, c in enumerate(plan) if float(c) > 0 and 0 < i < len(plan) - 1)

            def gives(ch_, a_, out_, pour_):
                a_['layer_costs'] = [a_['layer_costs'][k] if k != free else min(a_['layer_costs'])
                                     for k in range(len(plan))]
                return out_
            AP.spread_pours, was = gives, list(a['layer_costs'])
            _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
            a['layer_costs'] = was
            fan = next(args for kind, t, args in made[-1].calls if t == 'fanout_U1')
            expect(float(plane_costs(fan)[free]) < 0 and float(handed[-1][free]) < 0,
                   f"...and a layer given over to the rails is a plane to the fanout and the route step "
                   f"({plane_costs(fan)}, {handed[-1]})")
            # every layer poured after a kept bus step: the rails' layer opens, the grounds' keep the price the bus step's
            # chain gave them -- closed again, a ball whose only way out crosses one had none in the first pass
            AP.spread_pours = lambda ch_, a_, out_, pour_: out_
            AP.pour_other_layers = lambda ch_, a_, pour_, tag, keep_copper=False: 'others.kicad_pcb'
            made_fail, grounds = set(), {l for n, l in a['planes'] if n in a['grounds']}
            _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
            want = [AP.PLANE_FALLBACK_COST if l in grounds else 1.0 for l in a['layers']]
            expect([float(c) for c in handed[-1]] == want and grounds, f"every layer poured after the bus step: {handed[-1]}")
            made_fail = {'bus'}
            _quiet(AP.run_plan, 'in', 'out', a, '.', effort_factor=2.0)
            want = [-1.0 if l in grounds else 1.0 for l in a['layers']]
            expect([float(c) for c in handed[-1]] == want, f"...and without one: {handed[-1]}")
        finally:
            (AP.spread_pours, AP.seed_pours, AP.repour_after_bus, AP.repour_after_ends, AP.pour_other_layers) = saved_fed
            a['planes'] = []
    finally:
        AP.Chain, AP.bus_handoff, AP.route_passes, AP._bus_net_key = saved


def test_handoff():
    print("bus_handoff on board files")
    from kicad_parser import parse_kicad_pcb
    from protected_nets import persist_protected_nets
    with tempfile.TemporaryDirectory() as tmp:
        before, after = os.path.join(tmp, 'before.kicad_pcb'), os.path.join(tmp, 'after.kicad_pcb')
        shutil.copyfile(BUS, before)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(before)
        pad = next(p for p in pcb.footprints['U3'].pads if p.net_name and 'GND' not in p.net_name)
        text = open(before, encoding='utf-8').read().rstrip()
        assert text.endswith(')')
        seg = (f'\t(segment (start {pad.global_x:.4f} {pad.global_y:.4f}) '
               f'(end {pad.global_x + 0.5:.4f} {pad.global_y:.4f}) (width 0.1) (layer "F.Cu") '
               f'(net "{pad.net_name}") (uuid "00000000-0000-0000-0000-000000001234"))\n')
        open(after, 'w', encoding='utf-8').write(text[:-1] + seg + ')\n')
        evidence(after, 'board with a track end on a U3 pad')
        pro = after[:-len('.kicad_pcb')] + '.kicad_pro'
        with open(pro, 'w', encoding='utf-8') as fh:
            fh.write('{}\n')            # the records go only into an existing project
        persist_protected_nets(pro, {pad.net_name: 'bus'}, verbose=False)
        h = _quiet(AP.bus_handoff, before, after, ['U3', 'U4'])
    expect(h['served'] == ['U3'], f"the array with a new track end on a pad is served ({h['served']})")
    expect(h['nets'] == [pad.net_name], f"the nets protected after and not before ({h['nets']})")


def test_summary():
    print("route_bus's summary read")
    line = ('BUS U3->U4 K=45 round=1 lanes=45/45 vias=95 copper=984mm connected=0 drc=0 | on the '
            'board: vias=94 copper=974mm connected=1 drc=0 (bus 0, board 0 vs 0 in) planes=107 vs '
            '105 in walled=2 secs=855')
    g = AP.bus_grade_fields(line)
    expect(g == {'lanes': '45/45', 'vias': '94', 'copper': '974mm', 'connected': '1', 'drc': '0',
                 'walled': '2'}, f"the BUS line's fields, as graded on the board ({g})")
    d, res = AP.step_summary('bus', '', {'exit': 0, 'buses': [
        {'src': 'U3', 'dest': 'U4', 'exit': 0, 'grade': line}]}, None)
    expect(re.match(r'1/1 bus\(es\) handed on routed, U3->U4 lanes 45/45, 2 ball', res),
           f"its result line ({res})")
    expect(AP.step_summary('bus', '', None, None)[1] == 'no bus summary written',
           "no summary: said so")


def test_events_named():
    print("the bus step's events file, named in its step events")
    work = tempfile.mkdtemp()
    board = os.path.join(work, 'in.kicad_pcb')
    open(board, 'w').close()
    saved = {k: os.environ.get(k) for k in (AP.FAIL_STEPS_ENV, 'BUS_EVENTS')}
    os.environ[AP.FAIL_STEPS_ENV] = 'bus,route'
    os.environ['BUS_EVENTS'] = os.path.join(work, 'elsewhere.jsonl')
    try:
        ch = AP.Chain(board, work)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            ch.run('bus', ['{IN}', '{OUT}'], 'bus')
            ch.run('route', ['{IN}', '{OUT}'], 'route')
        evs = [json.loads(ln.split(': ', 1)[1]) for ln in buf.getvalue().splitlines()
               if ln.startswith('AUTOROUTE_STEP: ')]
        bus = [e for e in evs if e.get('tag') == 'bus']
        expect(bus and all(e.get('events') == AP.bus_events_path(e['board'] or bus[0]['board'])
                           for e in bus[:1])
               and bus[0]['events'].endswith(os.path.join('step01_bus.bus', 'events.jsonl')),
               f"the bus step names route_bus's own events file ({bus[:1]})")
        expect(not any(e.get('events') for e in evs if e.get('tag') == 'route'),
               "another step names none")
    finally:
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        shutil.rmtree(work, ignore_errors=True)


def main():
    test_plan()
    test_no_ortools()
    test_switch()
    test_keep_placement()
    test_bus_step()
    test_bus_clearance()
    test_run_plan()
    test_handoff()
    test_summary()
    test_events_named()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: autoroute bus step")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
