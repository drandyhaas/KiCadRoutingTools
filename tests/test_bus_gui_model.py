#!/usr/bin/env python3
"""The Bus tab's wx-free half (kicad_routing_plugin/bus_progress.py): the command it runs, the buses it names, and its
model of the step's events.

  python3 tests/test_bus_gui_model.py

1. build_argv is the CLI's command: the defaults give the bare `route_bus.py BOARD OUT`, a flag only where a control
   differs from route_bus's own default (routing_defaults), --bus in the routing order, sizes in route_bus.SIZE_ARGS
   order -- the order read from route_bus.py itself; find_argv never passes the escapes' track; a bad spec refused;
2. BusList: --find's buses, all checked, name none (the step finds them itself); an unchecked, moved, added or edited
   one names every checked row with --bus, in order; back to --find's names none again; a plan's list names its own;
3. RunModel on a negotiated group of two buses (events as the step writes them): the rows in order, every bus's
   result, its stages, a capture run's stages kept under its capture row, a loop's re-solve under the loop, the
   coupled solve under the routing stage, and the gauges' fractions -- the group's stages ended of those that will
   run, its buses finished of the routing stage's; a bus that goes on from chip to chip stands under the group its
   lines come from, from the first event on;
4. a bus whose process died (no end event) is FAILED with its log; the step's end closes what is still open;
5. describe() says something for every kind the step writes; the step's own router, run where the lanes left a net open,
   is a stage of the group: its row running, then what it joined, and one more in the gauge;
6. the python probe's verdict: a python lacking only OR-Tools is offered the install -- KiCad's own (pcbnew importable)
   too, since the step keeps pcbnew out of its processes --, one with a second problem is not, and a probe that stopped
   before its verdict line says so.
7. the Autorouter tab's bus step: EventsTail follows an events file as it grows -- a line still being written waits for
   the next poll --, its live line carries the latest event and the gauges' fractions, its lines every row indented by
   level, and finish() ends whatever is still running; plan_bus_line says the buses, the arrays served and the via, why
   the step will not run, the buses not taken (at most four, then how many more), and nothing for no record;
8. a long solve's progress events: the running row of the group's ends shows the best, the bound and the gap (a solve with no
   plan yet says so), its details are not filled with them, the status line reads them, and its end
   event replaces the text;
9. what the step and its tools say they are at (`said`): one that names no group is the group's at work, shown on its
   running row; after the last group, the step's own; the bar's fraction never falls over a whole run and stands at its
   end only once the step has ended.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'awx')]
from kicad_routing_plugin import bus_progress as bp  # noqa: E402
import routing_defaults as defaults  # noqa: E402

failures = []


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + str(detail)) if detail and not cond else ''}")
    if not cond:
        failures.append(label)


def ev(t, stage, kind, group=None, bus=None, **kw):
    return dict(v=1, t=1000.0 + t, pid=1, stage=stage, kind=kind, group=group, bus=bus, **kw)


def group_events():
    """A two-bus group U1 -> U2, U1 -> J4+J5, as the step writes it (negotiated, one round)."""
    a, b = 'U1:U2', 'U1:J4+J5'
    return [
        ev(0, 'step', 'start', buses=None),
        ev(1, 'step', 'plan', buses=[dict(src='U1', dest='U2', nets=22, why='between two ball arrays'),
                                     dict(src='U1', dest='J4+J5', nets=20, why='row parts')],
           left=[dict(src='U3', dest='J9', nets=5, why='a track passes between its pads')]),
        ev(1, 'group', 'start', group='U1', buses=[a, b], work='/w/U1-U2_J4+J5.bus'),
        ev(1, 'capture', 'start', group='U1', buses=[a, b]),
        ev(3, 'fanout', 'start', group='U1', bus=a, phase='capture', round=1),
        ev(9, 'capture', 'end', group='U1', bus=b, ok=True, secs=8, log='/w/cap/J4+J5.log'),
        ev(12, 'capture', 'end', group='U1', bus=a, ok=True, secs=11, log='/w/cap/U2.log'),
        ev(12, 'ends', 'start', group='U1', round=1, rounds=1, log='/w/group.log'),
        ev(42, 'ends', 'end', group='U1', round=1, exit=0, secs=30, log='/w/group.log'),
        ev(42, 'route', 'start', group='U1', buses=[a, b], negotiated=True),
        ev(43, 'bus', 'start', group='U1', bus=a, nets=22, k=22),
        ev(43, 'bus', 'start', group='U1', bus=b, nets=20, k=20),
        ev(44, 'fanout', 'start', group='U1', bus=a, round=1, log='/w/a/fo.log'),
        ev(45, 'fanout', 'end', group='U1', bus=a, round=1, exit=0, secs=2),
        ev(45, 'solve', 'start', group='U1', bus=a, round=1),
        ev(46, 'solve', 'end', group='U1', bus=a, status='FEASIBLE', secs=1, crossings=6, proved=False, plan=True,
           obj=9, bound=9),
        ev(46, 'coupled', 'start', group='U1', bus=a, round=1),
        ev(60, 'coupled', 'search', group='U1', bus=None, round=1, status='FEASIBLE', secs=14, cost=25.5,
           bound=25.0, broken=3, couplings=200),
        ev(61, 'coupled', 'end', group='U1', bus=a, round=1, joint=True, own=False, secs=15),
        ev(61, 'loop', 'start', group='U1', bus=a, round=1, log='/w/a/loop.log'),
        ev(70, 'solve', 'end', group='U1', bus=a, status='OPTIMAL', secs=3, crossings=6, proved=True, plan=True,
           obj=8, bound=8),
        ev(90, 'loop', 'end', group='U1', bus=a, round=1, exit=0, secs=46),
        ev(90, 'lay', 'start', group='U1', bus=a, round=1),
        ev(95, 'lay', 'end', group='U1', bus=a, round=1, laid=True, lanes='22/22', open=0, drc=0, vias=30,
           copper_mm=400),
        ev(96, 'bus', 'graded', group='U1', bus=a, vias=30, copper_mm=401, connected=True, drc=0),
        ev(96, 'bus', 'end', group='U1', bus=a, exit=0, routed=22, refused=0, secs=53),
        ev(97, 'bus', 'exit', group='U1', bus=a, exit=0, secs=55, log='/w/neg/U2/bus.log'),
        ev(98, 'bus', 'exit', group='U1', bus=b, exit=-9, secs=56, log='/w/neg/J4+J5/bus.log'),
        ev(99, 'merge', 'end', group='U1', conflicts=0, given_back=[]),
        ev(100, 'grade', 'end', group='U1', open=20, drc=0, walled=0),
        ev(100, 'group', 'end', group='U1', exit=1, open=20, drc=0, walled=0),
        ev(101, 'step', 'end', status=1, out='/w/bus.kicad_pcb'),
    ]


def main():
    print('1. build_argv: the CLI\'s own command')
    base = ['py', '-u', '-X', 'utf8', bp.ROUTE_BUS_SCRIPT, 'in.kicad_pcb', 'out.kicad_pcb']
    ok('defaults: the bare command', bp.build_argv('py', 'in.kicad_pcb', 'out.kicad_pcb', None, {
        'k': 0, 'inproc': False, 'pack': False}, {}) == base)
    argv = bp.build_argv('py', 'in.kicad_pcb', 'out.kicad_pcb', ['U1:U2', 'U1:J4+J5'],
                         {'k': 12, 'inproc': True, 'pack': True},
                         {'via_size': 0.35, 'clearance_ceiling': 0.1, 'track_width': 0.1, 'fanout_track_width': 0.08,
                          'clearance': None})
    ok('every option, the buses in order, the sizes in SIZE_ARGS order', argv == base + [
        '--bus', 'U1:U2', '--bus', 'U1:J4+J5', '--k', '12', '--inproc',
        '--pack', '--clearance-ceiling', '0.1', '--track-width', '0.1',
        '--fanout-track-width', '0.08', '--via-size', '0.35'], argv)
    ok('SIZE_ARGS read from route_bus.py', bp.SIZE_ARGS[:2] == ('clearance', 'clearance_ceiling')
       and 'fanout_track_width' in bp.SIZE_ARGS and len(bp.SIZE_ARGS) == 8, bp.SIZE_ARGS)
    import route_bus
    ok('...exactly route_bus.SIZE_ARGS', bp.SIZE_ARGS == tuple(route_bus.SIZE_ARGS))
    fa = bp.find_argv('py', 'in.kicad_pcb', '/f.json', {'track_width': 0.1, 'fanout_track_width': 0.08})
    ok('find_argv: --find, its listing, the sizes but the escapes\' track', fa == [
        'py', '-u', '-X', 'utf8', bp.ROUTE_BUS_SCRIPT, 'in.kicad_pcb', '--find', '--json-out', '/f.json',
        '--track-width', '0.1'], fa)
    ok('find_argv: the Escalation choice where it is not the default, as the step gets it',
       ['--escalation' in bp.find_argv('py', 'a', 'b', {}, escalation=e) for e in ('off', 'fab', None)] == [True, False, False])
    for bad in ('U1', 'U1:', ':U2', 'U1:U2:U3', 'U1:U2+'):
        try:
            bp.build_argv('py', 'a', 'b', [bad])
            ok(f'{bad!r} refused', False)
        except ValueError:
            ok(f'{bad!r} refused', True)

    print('2. BusList')
    bl = bp.BusList()
    bl.set_found({'buses': [dict(src='U1', dest='U2', nets=22, why='w'), dict(src='U1', dest='J4', nets=10, why='x')],
                  'left': [dict(src='U3', dest='J9', nets=5, why='y')], 'arrays': ['U1', 'U2']})
    ok("--find's buses: the run names none", bl.argv_buses() is None)
    bl.rows[1]['checked'] = False
    ok('one unchecked: the rest named', bl.argv_buses() == ['U1:U2'], bl.argv_buses())
    bl.rows[1]['checked'] = True
    bl.move(1, -1)
    ok('moved: named in the new order', bl.argv_buses() == ['U1:J4', 'U1:U2'], bl.argv_buses())
    bl.use_found()
    ok("back to --find's: none named", bl.argv_buses() is None and bl.checked() == ['U1:U2', 'U1:J4'])
    bl.add('U1:J5+J6')
    ok('added: every checked row named', bl.argv_buses() == ['U1:U2', 'U1:J4', 'U1:J5+J6'])
    bl.replace(2, 'U1:J6')
    ok('edited', bl.argv_buses() == ['U1:U2', 'U1:J4', 'U1:J6'])
    bl.set_named(['U1:J4'])
    ok("a plan's list: its own, its rows keep --find's nets", bl.argv_buses() == ['U1:J4'] and bl.rows[0]['nets'] == 10)
    empty = bp.BusList()
    ok('no --find yet and no rows: none named', empty.argv_buses() is None)
    empty.set_named(['U1:U2'])
    ok('no --find yet, a plan\'s list: named', empty.argv_buses() == ['U1:U2'])

    print('3. RunModel: a negotiated group of two buses')
    m = bp.RunModel()
    m.feed_all(group_events())
    flat = m.flat()
    labels = [(r['level'], r['label']) for r in flat]
    ok('the group first, then its stages, then each bus with its stages',
       labels[0] == (0, 'U1 group') and [l for l, _ in labels[:6]] == [0, 2, 2, 2, 2, 2], labels[:8])
    g = flat[0]
    gst = [r for r in flat if r['level'] == 2 and r['parent'] == g['key']]
    ok("the group's stages: capture, ends, route, merge, grade",
       [r['stage'] for r in gst] == ['capture', 'ends', 'route', 'merge', 'grade'], [r['stage'] for r in gst])
    ok('...all ended', all(r['state'] == 'done' for r in gst), [(r['stage'], r['state']) for r in gst])
    ends = gst[1]
    ok("the group's ends: found, its log named", ends['result'].startswith("the group's ends found")
       and ends['log'] == '/w/group.log', (ends['result'], ends['log']))
    route = gst[2]
    ok('the coupled solve under the routing stage', any('coupled solve round 1: [FEASIBLE]' in d
                                                        for d in route['details']), route['details'])
    ok('the routing stage: 2 of 2 buses finished', route['result'] == '2 of 2 buses finished', route['result'])
    a = m.rows[('b', 'U1:U2')]
    ok('bus U1:U2 done, its result lanes, vias, copper, open, DRC',
       a['state'] == 'done' and a['result'] == 'lanes 22/22; vias 30, copper 401 mm, open 0, DRC 0',
       (a['state'], a['result']))
    ast_ = [r for r in flat if r['parent'] == a['key']]
    ok("its stages: capture, fanout, solve, coupled, loop, lay",
       [r['stage'] for r in ast_] == ['capture', 'fanout', 'solve', 'coupled', 'loop', 'lay'],
       [r['stage'] for r in ast_])
    ok('the capture run\'s stages kept under its capture row',
       any('its ends taken from the field r1' in d for d in ast_[0]['details']), ast_[0]['details'])
    ok("the loop's re-solve under the loop", any(d.startswith('re-solve: solve: [OPTIMAL]')
                                                  for d in ast_[4]['details']), ast_[4]['details'])
    ok('elapsed: the loop 29 s', abs(m.elapsed(ast_[4], 2000.0) - 29.0) < 1e-6, m.elapsed(ast_[4], 2000.0))

    line = {'groups': {'U1': ['U1:U2', 'U1:U3', 'U2:U3']}}
    for first in (ev(0, 'step', 'start', buses=['U1:U2', 'U1:U3', 'U2:U3'], **line),
                  ev(0, 'step', 'plan', buses=[dict(src=s, dest=d, nets=9, why='w') for s, d in (('U1', 'U2'), ('U1', 'U3'), ('U2', 'U3'))], left=[], **line),
                  ev(0, 'group', 'start', group='U1', buses=['U1:U2', 'U1:U3', 'U2:U3'])):
        c = bp.RunModel()
        c.feed_all([first, ev(1, 'capture', 'start', group='U1', buses=['U1:U2', 'U1:U3', 'U2:U3'])]
                   + [ev(2 + k, 'capture', 'end', group='U1', bus=b, ok=True, secs=1) for k, b in enumerate(('U1:U2', 'U1:U3', 'U2:U3'))])
        ok(f"a bus from chip to chip under its lines' group ({first['stage']} {first['kind']} first)",
           [(r['level'], r['label']) for r in c.flat() if r['level'] < 2] == [(0, 'U1 group'), (1, 'U1 -> U2'), (1, 'U1 -> U3'), (1, 'U2 -> U3')]
           and next(r for r in c.flat() if r.get('stage') == 'capture')['result'] == '3 bus(es) captured', [(r['level'], r['label'], r['result']) for r in c.flat()])

    print('4. a bus whose process died: FAILED with its log; the step end closes the rest')
    b = m.rows[('b', 'U1:J4+J5')]
    ok('FAILED, its log named', b['state'] == 'failed' and b['log'] == '/w/neg/J4+J5/bus.log', (b['state'], b['log']))
    ok('no stage left running', not any(r['state'] == 'running' for r in flat))
    ok('the step done, status 1', m.step == 'done' and m.status == 1 and m.out == '/w/bus.kicad_pcb')
    fr = m.fractions()
    ok('gauges: 5 of 5 group stages, 2 of 2 buses', fr == {'stages': (5, 5), 'buses': (2, 2)}, fr)
    part = bp.RunModel()
    part.feed_all(group_events()[:11])
    fr = part.fractions()
    ok('mid-run: 2 of 5 stages ended (capture, ends), 0 of 2 buses', fr == {'stages': (2, 5), 'buses': (0, 2)}, fr)
    ok('the status line names the latest event',
       part.status_line(1050.0).startswith('[0:43] U1:U2: 22 nets'), part.status_line(1050.0))
    two = bp.RunModel()
    two.feed_all(group_events()[:4] + [ev(12, 'capture', 'start', group='U1', buses=['U1:U2', 'U1:J4+J5'])])
    ok('a group laid again adds its five stages to the count', two.fractions()['stages'] == (0, 10),
       two.fractions())

    print('5. describe() for every kind')
    for e in group_events():
        d = bp.describe(e)
        ok(f"{e['stage']} {e['kind']}: {d[:70]}", bool(d) and d != f"{e['stage']} {e['kind']}")

    last = [ev(100, 'router', 'start', group='U1', parts=['U2'], nets=2),
            ev(108, 'router', 'round', group='U1', round=1, open=1, bus_open=0, drc=0, walled=0, relaid=False),
            ev(120, 'router', 'end', group='U1', open=0, nets=2, kept=2, rounds=2, secs=20)]
    for e in last:
        d = bp.describe(e)
        ok(f"{e['stage']} {e['kind']}: {d[:70]}", bool(d) and d != f"{e['stage']} {e['kind']}")
    rt = bp.RunModel()
    rt.feed_all(group_events()[:-2] + last[:2])
    row = next(r for r in rt.flat() if r.get('stage') == 'router')
    ok('its row runs, one more stage to count', row['state'] == 'running' and rt.fractions()['stages'] == (5, 6)
       and any('1 still open' in d for d in row['details']), (row['state'], rt.fractions(), row['details']))
    rt.feed_all(last[2:] + group_events()[-2:])
    ok('...and ends with what it joined', row['state'] == 'done' and 'all joined' in row['result']
       and rt.fractions()['stages'] == (6, 6), (row['state'], row['result'], rt.fractions()))

    print('6. the python probe\'s verdict')
    v = bp.probe_verdict(3, 'python 3.9.13\nPCBNEW_IMPORTABLE\nPROBLEM: route_bus.py does not parse\n'
                            'PROBLEM: ERROR: ... ortools: not installed\nNOT OK\n')
    ok('two problems: not installable, pcbnew said', not v['ok'] and len(v['problems']) == 2 and v['pcbnew']
       and not v['installable'], v)
    v = bp.probe_verdict(3, 'python 3.11.5\nPCBNEW_IMPORTABLE\nPROBLEM: ERROR: ... ortools: not installed\nNOT OK\n')
    ok('KiCad\'s own python lacking only OR-Tools: installable (the step keeps pcbnew out)',
       v['installable'] and v['pcbnew'] and not v['ok'], v)
    v = bp.probe_verdict(3, 'python 3.12.1\nPROBLEM: ERROR: ... ortools: not installed\nNOT OK\n')
    ok('a python without pcbnew lacking only OR-Tools: installable', v['installable'] and not v['ok'], v)
    v = bp.probe_verdict(-11, 'python 3.9.13\nPCBNEW_IMPORTABLE\n')
    ok('a probe that stopped before its verdict: said so, not installable', not v['ok'] and any(
        'stopped' in p_ for p_ in v['problems']) and not v['installable'], v)
    v = bp.probe_verdict(0, 'python 3.14.8\nOK\n')
    ok('a ready python', v['ok'] and not v['problems'], v)
    v = bp.probe_verdict(1, '')
    ok('no output at all: not ready, said so', not v['ok'] and v['problems'], v)

    print('7. the Autorouter tab\'s bus step')
    import json
    import tempfile
    evs = group_events()
    d = tempfile.mkdtemp()
    path = os.path.join(d, 'events.jsonl')
    tail = bp.EventsTail(path)
    ok('no file yet: nothing read, no live line', not tail.poll() and tail.live(1000.0) == '')
    half = evs[:20]
    with open(path, 'w') as f:
        f.write(''.join(json.dumps(e) + '\n' for e in half) + json.dumps(evs[20])[:15])
    ok('the whole lines read, the one being written left', tail.poll() and tail.model.events == 20,
       tail.model.events)
    live = tail.live(1050.0)
    ok('the live line: the latest event and the stage gauge', 'U1' in live and 'group stages' in live, live)
    with open(path, 'w') as f:
        f.write(''.join(json.dumps(e) + '\n' for e in evs))
    ok('the rest read on the next poll', tail.poll() and tail.model.events == len(evs), tail.model.events)
    ok('nothing new: no change', not tail.poll())
    lines = tail.lines(1200.0)
    ok('lines: the group first, its buses and stages indented under it',
       lines and lines[0].startswith('U1') and any(l_.startswith('  ') for l_ in lines)
       and any('U1:U2' in l_ or 'U2' in l_ for l_ in lines[1:]), lines[:4])
    t2 = bp.EventsTail(path + '.2')
    with open(path + '.2', 'w') as f:
        f.write(''.join(json.dumps(e) + '\n' for e in evs[:25]))
    t2.finish(1500.0, 'the step ended')
    ok('finish: nothing left running', not any(r['state'] == 'running' for r in t2.model.rows.values()))

    bus = {'buses': [{'src': 'U1', 'dest': 'U2', 'nets': 34, 'why': 'a memory bus'}], 'arrays': ['U1', 'U2'],
           'not_taken': [{'src': 'U1', 'dest': f'J{i}', 'nets': 4, 'why': 'too few nets'} for i in range(6)],
           'via': 0.45, 'drill': 0.2, 'missing': None, 'error': None}
    line = bp.plan_bus_line(bus)
    ok('plan line: the bus, its arrays and via, four not taken and how many more',
       'U1 -> U2 (34 nets)' in line and 'U1, U2' in line and '0.45/0.2' in line and 'J3' in line
       and 'J4' not in line and '2 more' in line, line)
    line = bp.plan_bus_line(dict(bus, missing='the bus step needs ortools: not installed'))
    ok('plan line: why the step will not run', 'NOT RUN: the bus step needs ortools' in line, line)
    line = bp.plan_bus_line(dict(bus, buses=[], not_taken=bus['not_taken'][:1]))
    ok('plan line: no bus, the one not taken', line.startswith('Buses: none') and 'J0' in line, line)
    ok('plan line: an error said', 'could not' in bp.plan_bus_line(dict(bus, error='the buses could not be found')))
    ok('plan line: none for no record', bp.plan_bus_line(None) is None)

    print('8. a long solve\'s progress')
    m = bp.RunModel()
    evs = group_events()
    upto = next(i for i, e in enumerate(evs) if e['stage'] == 'ends' and e['kind'] == 'start')
    m.feed_all(evs[:upto + 1])
    m.feed(ev(13, 'ends', 'progress', group='U1', label='the start', best=None, bound=2610.0, secs=1))
    row = next(r for r in m.flat() if r.get('stage') == 'ends')
    ok('no plan yet: said so with the bound', 'no plan yet' in (row['result'] or '') and '2610' in row['result'],
       row['result'])
    nd = len(row['details'])
    m.feed(ev(14, 'ends', 'progress', group='U1', label='the start', best=3073.5, bound=2610.2, secs=2))
    ok('the running row: best, bound, the gap', row['result'].startswith('the start: best 3073.5, bound 2610.2 (15.1 %'),
       row['result'])
    ok('its details not filled with progress', len(row['details']) == nd, row['details'])
    ok('the status line reads it', '15.1 %' in m.status_line(1015.0), m.status_line(1015.0))
    m.feed(ev(15, 'ends', 'progress', group='U1', label='order 2', doing='looking for places', left=12, of=230, secs=45))
    ok('the ends\' search: what it does and who still waits',
       row['result'] == 'order 2: looking for places, 12 of 230 still to go, 0:45', row['result'])
    m.feed_all(evs[upto + 1:])
    ok('the ends\' end replaces it', 'best 3073.5' not in (row['result'] or ''), row['result'])

    print('9. what the step says it is at, and how far')
    m, fr = bp.RunModel(), []
    evs = group_events()
    for e in evs:
        for more in (0, 20):
            m.feed(dict(e, t=e['t'] + more) if not more else
                   dict(ev(0, 'work', 'progress', said='tied (3/9)'), t=e['t'] + 0.001, group=None, bus=None))
            fr.append(m.fraction())
            at = [r for r in m.flat() if r['result'] == 'tied (3/9)']
            if more and e['stage'] == 'ends' and e['kind'] == 'start':
                ok('a word of no group: on the running row of the group at work', [r.get('stage') for r in at] == ['ends'], at)
                ok('...and in its name on the status line', 'U1: tied (3/9)' in m.status_line(e['t']), m.status_line(e['t']))
    ok('no row keeps such a word once its next stage or its end has come', not [r['label'] for r in m.flat() if r['result'] == 'tied (3/9)'],
       [(r['label'], r['result']) for r in m.flat()])
    ended = next(i for i, e in enumerate(evs) if e['stage'] == 'step' and e['kind'] == 'end')
    ok('the fraction never falls', all(b >= a for a, b in zip(fr, fr[1:])), [round(f, 3) for f in fr])
    ok('...and is whole only once the step has ended', max(fr[:2 * ended]) < 1.0 and fr[2 * ended] == 1.0,
       (max(fr[:2 * ended]), fr[2 * ended:]))

    m = bp.RunModel()
    m.feed_all(evs[:-1])
    g = m.rows[('g', 'U1')]
    was = g['result']
    m.feed(ev(200, 'router', 'start', group='U1', parts=['J1'], nets=3))
    m.feed(dict(ev(0, 'work', 'progress', said='a net (1/3)'), t=1201.0, group=None, bus=None))
    ok('the router\'s stage after the group\'s end shows its words, and the group what it was handed on with',
       [r['result'] for r in m.flat() if r.get('stage') == 'router'] == ['a net (1/3)'] and g['result'] == was != '', (was, g['result']))

    print('\nFAILED: ' + ', '.join(failures) if failures else '\nALL OK')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
