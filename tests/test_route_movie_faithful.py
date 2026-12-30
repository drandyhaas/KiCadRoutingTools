#!/usr/bin/env python3
"""The routing movie says what a step did, and plays the run that shipped (py_router/route_movie.py, movie3d/route3d.py).

  python3 tests/test_route_movie_faithful.py

What a step changed beyond its router events used to be drawn as rips and new copper alike: a step whose closing passes
only cut its tracks into fewer pieces turned them all red. And an Autorouter run's work folder was played by its files'
names, the tries it did not keep among them. This pins:

1. step_changes: a track cut into other pieces, or narrower, or a smaller via at its place, is no change; one on
   the same line and wider is `wider`, a via at its place and larger is `larger`; a net with about as much copper as before, drawn another way, is `again` (its stairs
   taken out too, where a new straight piece lies along most of the old), one that only lost `off`, one that got copper
   `laid`, a trimmed stub's end or not;
2. change_frames: what goes and what comes over the frames is the whole difference, and only what is new is lit, only
   what was taken off red;
3. autoroute_boards: the boards behind the one plan.json ships, from any folder, without the tries, with a board made
   between two steps in its place; an unknown --final refused by name; chain_input the run's own input; chain_steps: each
   step's words are the run's own (the planned row's, its parent's, a decision's; its result); of a run of two chains the
   one whose board shipped;
3b. a chain an agent planned: it ends on the board its finishing command made (autoroute.py --finish --given B, and the
   shift out of the frame), never on B; that command is played by the steps of its own folder; the stress harness's
   final board is the same;
4. a step's opening says the parts it moved, the nets it poured, by layer, and the board moved as a whole -- by any shift
   the chain may choose --, and the copper on screen moves with it;
5. route_trace: the copper the run's plan lays before its nets comes first, an event a net, named `plan` with its supply
   pads counted, and so does a route taken from the plan; HOW THE PLAN CAME ABOUT is kept a moment at a time, only the ways
   that changed, and plan_frames tells it: rounds, the last routes placed, what is kept; a moment it does not know is
   refused, not told as another. A narrated movie says the run's words as a voice can say them;
6. the 2D and the 3D player end every step on the copper of that step's board and say the same words; the plan's ways
   stand on the board until their net is laid, and go without a red frame.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('py_router', 'movie3d'):
    sys.path.insert(0, os.path.join(ROOT, d))

import route3d  # noqa: E402
import route_movie as rm  # noqa: E402
import route_trace  # noqa: E402

fails = []


def check(ok, what, got=None):
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f'  [{got}]'))
    if not ok:
        fails.append(what)


def S(x1, y1, x2, y2, w=0.2, net=1, layer='F.Cu'):
    return rm._S(x1, y1, x2, y2, w, layer, net)


def V(x, y, size=0.5, net=1):
    return rm._V(x, y, size, 0.3, ['F.Cu', 'B.Cu'], net)


def keyed(*items):
    return ({rm._skey(o): o for o in items if isinstance(o, rm._S)}, {rm._vkey(o): o for o in items if isinstance(o, rm._V)})


def kinds(was, now):
    ch = rm.step_changes(*keyed(*was), *keyed(*now))
    return {k: (len(a), len(b)) for k, (a, b) in ch.items() if a or b}


# ---- 1. what a step changed
check(kinds([S(0, 0, 5, 0), S(5, 0, 10, 0)], [S(0, 0, 10, 0)]) == {'same': (2, 1)}, '1. a track in fewer pieces is the same track')
check(kinds([S(0, 0, 10, 0, 0.3)], [S(0, 0, 10, 0, 0.2)]) == {'same': (1, 1)}, '1. ...and so is a narrower one')
check(kinds([V(1, 1, 0.5)], [V(1, 1, 0.4)]) == {'same': (1, 1)}, '1. ...and a smaller via at its place')
check(kinds([V(1, 1, 0.4), V(3, 1, 0.4)], [V(1, 1, 0.5), V(5, 1, 0.5)])['larger'] == (1, 1), '1. a larger via at its place is `larger`')
got = kinds([S(0, 0, 10, 0, 0.2)], [S(0, 0, 4, 0, 0.2), S(4, 0, 10, 0, 0.5)])
check(got == {'same': (1, 1), 'wider': (0, 1)}, '1. a wider piece on the old line is `wider`, the rest the same', got)
check(kinds([S(0, 0, 10, 0)], []) == {'off': (1, 0)}, '1. a net that only lost copper: `off`')
got = kinds([S(0, 0, 10, 0)], [S(0, 0, 0, 3), S(0, 3, 10, 3), S(10, 3, 10, 0)])
check(got == {'again': (1, 3)}, '1. a net drawn another way: `again`', got)
bump = [S(0, 0, 4, 0), S(4, 0, 4, 1), S(4, 1, 4.4, 1), S(4.4, 1, 4.4, 0), S(4.4, 0, 10, 0)]
got = kinds([S(0, 0, 10, 0)], bump)
check(got == {'same': (0, 2), 'longer': (1, 3)}, '1. a net drawn out between the ends it had: `longer`', got)
check(kinds([S(0, 0, 10, 0)], [*bump, V(10, 0)]).get('longer') is None and kinds(bump, [S(0, 0, 10, 0)]).get('longer') is None, '1. ...not with a via that is new, nor the way back')
got = kinds([S(0, 0, 1, 0), S(1, 0, 1, 0.5)], [S(0, 0, 1, 0), S(1, 0, 30, 0), V(30, 0)])
check(got == {'laid': (1, 2)}, '1. a net routed, its stub\'s end trimmed: `laid`', got)
got = kinds([S(0, 0, 20, 0), S(20, 0, 20.2, 0.2), S(20.2, 0.2, 21, 0.2)], [S(0, 0, 20.8, 0), S(20.8, 0, 21, 0.2)])
check(got == {'same': (1, 0), 'again': (2, 2)}, '1. a net\'s last corner moved on, its new straight piece along the old one: `again`', got)
got = kinds([S(0, 0, 10, 0, net=1)], [S(0, 0, 10, 0, net=1, layer='B.Cu')])
check(got == {'again': (1, 1)}, '1. the same line on another layer is no `same`', got)

# ---- 2. the frames
pcb = types.SimpleNamespace(nets={i: types.SimpleNamespace(name=n) for i, n in enumerate(('', 'A', 'B', 'C', 'D', 'E', 'F'))})
was = [S(0, 0, 5, 0), S(5, 0, 10, 0), S(0, 5, 10, 5, 0.2, 2), S(0, 9, 10, 9, 0.2, 3), S(0, 20, 10, 20, 0.2, 5), S(0, 30, 10, 30, 0.2, 6)]
now = [S(0, 0, 10, 0), S(0, 5, 10, 5, 0.6, 2), S(0, 12, 9, 12, 0.2, 4), S(0, 20, 0, 22, 0.2, 5), S(0, 22, 10, 22, 0.2, 5),
       *(S(s.start_x, s.start_y + 30, s.end_x, s.end_y + 30, 0.2, 6) for s in bump)]
A, B = keyed(*was), keyed(*now)
fr = rm.change_frames('s', pcb, rm.step_changes(*A, *B), True)
live = dict(A[0])
for _label, went, came, _show in fr:
    for o in went:
        live.pop(rm._skey(o), None)
    live.update({rm._skey(o): o for o in came})
check(set(live) == set(B[0]), '2. the frames together are the whole difference')
check([f[0].split(': ', 1)[1] for f in fr] == ['taken off at its end, 10.0 mm: C', 'drawn again at its end, 2.0 mm longer: E',
                                               'made wider at its end, 1/1: B', 'made longer by 2.0 mm at its end, 1/1: F', 'laid at its end, 1/1: D'], '2. each kind in its words', [f[0] for f in fr])
lit = {o.net_id for _l, went, _c, show in fr for o in show if not any(o is w for w in went)}
check(lit == {2, 4, 5, 6}, '2. lit: the wider, the longer, the redrawn and the new; never a track only cut into other pieces', lit)

# ---- 3. an Autorouter run
with tempfile.TemporaryDirectory() as td:
    old = '/another/machine/out.kicad_pcb.autoroute'
    step = lambda tag, a, b, ok=True: {'tag': tag, 'ok': ok, 'argv': ['route.py', f'{old}/{a}.kicad_pcb', f'{old}/{b}.kicad_pcb', '--nets', '*']}  # noqa: E731
    plan = {'steps': [step('planes', 'input', 'step01_planes'), step('fanout', 'step01_planes', 'step02_fanout'),
                      step('fanout_r1', 'step01_planes', 'step03_fanout_r1'), step('diffpairs', 'step03_fanout_r1', 'step04_diffpairs'),
                      step('route', 'step05_uncoupled', 'step06_route'), step('route_floor', 'step05_uncoupled', 'step07_route_floor'),
                      step('rails', 'step06_route', 'step08_rails')],
            'decisions': [{'tag': 'fanout_r1', 'board': f'{old}/step03_fanout_r1.kicad_pcb'},
                          {'tag': 'diffpairs', 'board': f'{old}/step05_uncoupled.kicad_pcb', 'step': 'uncoupled'}],
            'final': f'{old}/step08_rails.kicad_pcb'}
    json.dump(plan, open(os.path.join(td, 'plan.json'), 'w'))
    for n in ('input', 'step01_planes', 'step02_fanout', 'step03_fanout_r1', 'step04_diffpairs', 'step05_uncoupled',
              'step06_route', 'step07_route_floor', 'step08_rails'):
        open(os.path.join(td, n + '.kicad_pcb'), 'w').close()
    names = lambda bs: [os.path.basename(b)[4:6] for b in bs]                         # noqa: E731
    got = names(rm.run_boards(td))
    check(got == ['01', '03', '04', '05', '06', '08'], '3. the boards behind the one that shipped, without the tries', got)
    got = names(rm.run_boards(td, final='step07_route_floor.kicad_pcb'))
    check(got == ['01', '03', '04', '05', '07'], '3. --final names another board\'s line', got)
    try:
        rm.run_boards(td, final='nope.kicad_pcb')
        check(False, '3. a board no step writes is refused')
    except ValueError as e:
        check('nope.kicad_pcb' in str(e), '3. a board no step writes is refused by name', e)
    check(rm.chain_input(td) == os.path.join(td, 'input.kicad_pcb'), '3. it starts from the run\'s own input')
    for s, more in zip(plan['steps'], ({'tool': 'planes', 'result': 'poured'}, {'tool': 'qfn', 'result': 'escaped 3/4'}, {'tool': 'qfn', 'parent': 'fanout'},
                                       {'tool': 'diff'}, {'tool': 'route', 'result': '0 open'}, {'tool': 'route'}, {'tool': 'route', 'parent': 'fanout'})):
        s.update(more)
    plan['decisions'][1]['why'] = 'took it up'
    plan['plan'] = {'steps': [{'tag': 'planes', 'tool': 'planes', 'what': 'pour GND'}, {'tag': 'fanout', 'tool': 'qfn', 'what': 'fan out U1'},
                              {'tag': 'route', 'tool': 'route', 'what': 'route every net'}]}
    json.dump(plan, open(os.path.join(td, 'plan.json'), 'w'))
    got = [(n[4:6], what, how) for n, _b, what, how in rm.chain_steps(rm.run_boards(td))]
    check(got == [('01', 'pour GND', 'poured'), ('03', 'fan out U1', ''), ('04', '', ''), ('05', 'took it up', ''), ('06', 'route every net', '0 open'),
                  ('08', '', '')], '3. each step in the run\'s own words: its row\'s, its parent\'s of the same tool, a decision\'s', got)
    plan['grade'] = {'open': 1, 'drc': 0}
    json.dump(plan, open(os.path.join(td, 'plan.json'), 'w'))
    check(rm.shipped_words(rm.run_boards(td)) == 'step08_rails: the board that ships, 1 net open, 0 rule violations', '3. ...and the board it ships its grade',
          rm.shipped_words(rm.run_boards(td)))
    second = os.path.join(td, 'with_bus')
    os.makedirs(second)
    json.dump({'steps': [{'tag': 'route', 'argv': ['route.py', f'{old}/with_bus/input.kicad_pcb', f'{old}/with_bus/step01_route.kicad_pcb']}],
               'final': f'{old}/with_bus/step01_route.kicad_pcb', 'grade': {'open': 0, 'drc': 0}}, open(os.path.join(second, 'plan.json'), 'w'))
    for n in ('input', 'step01_route'):
        open(os.path.join(second, n + '.kicad_pcb'), 'w').close()
    check(len(rm.run_boards(td)) == 6 and rm.chain_input(td) == os.path.join(td, 'input.kicad_pcb'), '3. a second chain whose board did not ship is not played')
    json.dump(dict(plan, ships='with_bus'), open(os.path.join(td, 'plan.json'), 'w'))
    got = rm.run_boards(td), rm.chain_input(td), rm.shipped_words(rm.run_boards(td))
    check(got == ([os.path.join(second, 'step01_route.kicad_pcb')], os.path.join(second, 'input.kicad_pcb'), 'step01_route: the board that ships, 0 nets open, 0 rule violations'),
          '3. ...one whose board did is, alone', got)
    json.dump({'steps': [{'tag': 'frame_back', 'tool': 'frame', 'argv': ['x.py', 'a.kicad_pcb', 'b.kicad_pcb', '--shift', '0.05', '-0.02'],
                          'result': 'b.kicad_pcb = a.kicad_pcb shifted by (0.05, -0.02) mm, every pad checked'}], 'final': 'b.kicad_pcb'},
              open(os.path.join(td, 'plan.json'), 'w'))
    check(rm.run_words(td)['b.kicad_pcb'][1] == 'the whole board moved by (0.05, -0.02) mm', '3. a shift of the board is told by how much, no more',
          rm.run_words(td))
    os.remove(os.path.join(td, 'plan.json'))
    check(len(rm.run_boards(td)) == 8, '3. a folder with no plan.json is played by its files, as before')
    stopped = os.path.join(td, 'x.kicad_pcb.autoroute')
    os.makedirs(stopped)
    open(os.path.join(stopped, 'input.kicad_pcb'), 'w').close()
    check(rm.chain_input(stopped) == os.path.join(stopped, 'input.kicad_pcb'), '3. an Autorouter run that did not finish starts from its input too')

# ---- 3b. an agent's chain, its finishing command last
sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress'))
from render_run import final_board_of  # noqa: E402
with tempfile.TemporaryDirectory() as td:
    def files(*ns):
        for n in ns:
            open(os.path.join(td, n + '.kicad_pcb'), 'w').close()

    def chain(*cmds):
        open(os.path.join(td, 'redo_commands.sh'), 'w').write(''.join(f'python3 -X utf8 {c}\n' for c in cmds))
        return [n for n, *_x in rm.chain_steps(rm.run_boards(td))]
    route = ('py_router/route_planes.py /b/board.kicad_pcb s1.kicad_pcb --nets GND', 'py_router/route.py s1.kicad_pcb s2_try.kicad_pcb',
             'py_router/route.py s1.kicad_pcb board_final.kicad_pcb')
    finish = 'py_router/autoroute.py board_final.kicad_pcb board_finished.kicad_pcb --finish --given /b/board.kicad_pcb'
    files('s1', 's2_try', 'board_final', 'board_finished', 'home')
    check(chain(*route) == ['s1', 'board_final'], '3b. the board named final ends the chain', chain(*route))
    got = chain(*route, finish)
    check(got == ['s1', 'board_final', 'board_finished'], '3b. ...and where a finishing command goes on from it, the board that one made', got)
    check(os.path.basename(final_board_of(td)) == 'board_finished.kicad_pcb', '3b. ...for the stress harness too', final_board_of(td))
    got = chain(*route, finish, 'py_router/board_frame.py board_finished.kicad_pcb home.kicad_pcb --shift 0.01 0', 'py_tools/check_drc.py home.kicad_pcb')
    check(got == ['s1', 'board_final', 'board_finished', 'home'], '3b. ...and the shift out of its frame', got)
    inner = os.path.join(td, 'board_finished.kicad_pcb.autoroute')
    os.makedirs(inner)
    for n in ('input', 'step01_straight', 'step02_ground'):
        open(os.path.join(inner, n + '.kicad_pcb'), 'w').close()
    json.dump({'steps': [{'tag': t_, 'tool': t_, 'argv': ['x.py', a + '.kicad_pcb', b + '.kicad_pcb', '--given', '/b/board.kicad_pcb'], 'result': 'kept'} for t_, a, b in
                         (('straight', 'input', 'step01_straight'), ('ground', 'step01_straight', 'step02_ground'))],
               'plan': {'steps': [{'tag': 'ground', 'tool': 'ground', 'what': 'pour GND'}]}, 'final': 'step02_ground.kicad_pcb'},
              open(os.path.join(inner, 'plan.json'), 'w'))
    chain(*route, finish)
    got = [(n, what, how) for n, _b, what, how in rm.chain_steps(rm.run_boards(td))]
    check(got == [('s1', 'route_planes.py', ''), ('board_final', 'route.py', ''), ('board_finished step01_straight', '', 'kept'),
                  ('board_finished step02_ground', 'pour GND', 'kept')], '3b. the finishing command is played by its own steps, the others named by their tool', got)

# ---- 4. a step's opening
def board(parts, zones=()):
    return types.SimpleNamespace(footprints={r: types.SimpleNamespace(x=x, y=y, rotation=q, layer='F.Cu') for r, (x, y, q) in parts.items()},
                                 zones=[types.SimpleNamespace(net_id=n, layer=la) for n, la in zones], nets=pcb.nets)


b0 = board({'U1': (10, 10, 0), 'C1': (5, 5, 90), 'C2': (7, 5, 90)}, [(1, 'In1.Cu')])
b1 = board({'U1': (10, 10, 0), 'C1': (5, 5.4, 90), 'C2': (7, 5, 90)}, [(1, 'In1.Cu'), (2, 'In2.Cu')])
b2 = board({'U1': (10.05, 9.975, 0), 'C1': (5.05, 4.975, 90), 'C2': (7.05, 4.975, 90)}, [(1, 'In1.Cu')])
check(rm.step_opening('s', b0, b1, rm.board_shift(b0, b1)) == 's: 1 part moved: C1; poured B on In2.Cu', '4. a part moved and a net poured')
b3 = board({'U1': (10, 10, 0)}, [(1, 'In1.Cu'), (1, 'F.Cu'), (1, 'B.Cu')])
check(rm.step_opening('s', board({'U1': (10, 10, 0)}, [(1, 'In1.Cu')]), b3, None) == 's: poured A on F.Cu and B.Cu', '4. a net poured on more layers, by layer')
off = [(dx, dy) for dx in (0.01235, -0.02415, 0.035715) for dy in (0.04995, 0.0, -0.00125)
       if rm.board_shift(b0, board({r: (f.x + dx, f.y + dy, f.rotation) for r, f in b0.footprints.items()})) != (dx, dy)]
check(not off, '4. any shift to the nanometre is one', off)
check(rm.board_shift(b0, b2) == (0.05, -0.025) and rm.board_shift(b0, b1) is None, '4. the board moved as a whole is told from a part moved',
      rm.board_shift(b0, b2))
check(rm.step_opening('s', b0, b0, None) is None, '4. nothing moved, nothing said')
ls, lv = rm.shifted(*keyed(S(0, 0, 10, 0), V(1, 1)), 0.05, -0.025)
check(kinds(list(ls.values()) + list(lv.values()), [S(0.05, -0.025, 10.05, -0.025), V(1.05, 0.975)]) == {}, '4. the copper on screen moves with it')

# ---- 5. the plan's copper in the trace
pd = types.SimpleNamespace(_route_trace={'layers': ['F.Cu', 'B.Cu'], 'events': []}, nets=pcb.nets)
route_trace.planned(pd, [{'new_segments': [S(0, 0, 1, 0, net=1)], 'new_vias': [V(1, 0, net=1)]}, {'new_segments': [], 'new_vias': [], 'tap': 'B at C2.1', 'net_id': 2},
                         {'new_segments': [], 'new_vias': [V(3, 3, net=2)], 'tap': 'B at C1.1', 'net_id': 2},
                         {'new_segments': [S(4, 0, 5, 0, net=1)], 'new_vias': []}])
route_trace.record(pd, [S(0, 5, 9, 5, net=3)], [], {'net_id': 3, 'by_plan': True}, 'route')
route_trace.record(pd, [S(0, 7, 9, 7, net=4)], [], {'net_id': 4}, 'route')
route_trace.record(pd, [S(0, 5, 9, 5, net=3)], [], {'net_id': 3, 'by_plan': True}, 'rip')
got = [(e['event'], e['net_name'], len(e.get('add_s', ())), len(e.get('add_v', ()))) for e in pd._route_trace['events']]
check(got == [('plan', 'A', 2, 1), ('plan', 'B', 0, 1), ('plan', 'C', 1, 0), ('route', 'D', 1, 0), ('rip', 'C', 0, 0)],
      '5. the plan\'s own copper first, an event a net; a planned route `plan`, any other `route`, a rip a rip', got)
check([rm.event_label('s', 0, 1, 5, e) for e in pd._route_trace['events'][:2]] ==
      ['s: 1/5 laid as planned: A', 's: 1/5 laid as planned: the vias of 2 supply pads of B'], '5. and said so, two pads with one way as two')

pd = types.SimpleNamespace(_route_trace={'layers': ['F.Cu', 'B.Cu'], 'events': []}, nets=pcb.nets,
                           board_info=types.SimpleNamespace(copper_layers=['F.Cu', 'B.Cu'], board_bounds=None))
os.environ.pop('KICAD_ROUTE_TRACE', None)
route_trace.plan_watch(pd)
check(getattr(pd, '_plan_watch', None) is None, '5. a run not recorded keeps nothing of its plan')
os.environ['KICAD_ROUTE_TRACE'] = '1'
route_trace.plan_watch(pd)
starts = [dict(nid=2, name='B', first=[1]), dict(nid=3, name='C'), dict(nid=4, name='D'), dict(nid=1, name='A at C1.1', tap=((), (), (), ()))]
way = lambda ps: {k: [[[p[0], 0.0, 'F.Cu'], [p[0], 5.0, 'F.Cu'], [p[0], 5.0, 'B.Cu'], [9.0, 5.0, 'B.Cu']]] for k, p in ps.items()}   # noqa: E731
tell = lambda what, on=(), **m: pd._plan_watch(what, starts, way, [starts[k] for k in on], **m)                                      # noqa: E731
tell('supplies', found=1)
for k, c in enumerate((2, 3, 4), 1):
    starts[k]['path'] = [c]
tell('round', on=(1, 2), n=1, found=3)
starts[1]['path'] = [2]                             # (found again, and the same way: no change)
starts[2]['path'] = [6]
tell('round', on=(1, 2), n=2, found=2)
starts[1]['path'], starts[2]['path'] = [7], None
tell('placed', name='C', off=1, wait=2)
starts[0].pop('first')
starts[0]['path'] = [1]
tell('placed', name='B', off=0, wait=1)
starts[2]['path'] = [6]
tell('left', name='D', wait=0)
tell('kept', kept=[0, 1, 3], nets=3, planned=2, part=0, rounds=2, pads=1, pads_kept=1)
route_trace.plan_told(pd)
got = [[k for k, _w in m['ways']] for m in pd._plan_trace['moments']]
check(got == [[0], [1, 2, 3], [2], [1, 2], [], [2], []], '5. how the plan came about: a moment keeps the ways that changed, no more', got)
pd._route_trace['events'] = [{'event': 'plan'}]
with tempfile.TemporaryDirectory() as td:
    with contextlib.redirect_stdout(io.StringIO()):
        route_trace.dump(pd, os.path.join(td, 'x.kicad_pcb'))
    PLAN = json.load(open(os.path.join(td, 'x_routetrace.json')))['plan']
os.environ.pop('KICAD_ROUTE_TRACE')
fr = rm.plan_frames('s', PLAN)
check([f[0] for f in fr] == ['s: the plan, before a net is laid: 3 nets and the vias of 1 supply pad together, 1 supply first',
                             's: the plan, round 1: 3 routes found, 2 of 4 on another\'s ground',
                             's: the plan, round 2: 2 routes found again, 2 of 4 on another\'s ground',
                             's: the plan, one route at a time: C placed, 1 other taken up for it, 2 to go',
                             's: the plan, one route at a time: B placed, 1 to go',
                             's: the plan, one route at a time: D has had its turns, the search\'s now, 0 to go',
                             's: the plan, made in 2 rounds: 2 of 3 nets, 1 of 1 supply pad'], '5. ...and is told so', [f[0] for f in fr])
got = [(sorted(ways), sorted(lit)) for _l, ways, lit, _n in fr]
check(got == [([0], [0]), ([0, 1, 2, 3], [1, 2]), ([0, 1, 2, 3], [1, 2]), ([0, 1, 3], [1]), ([0, 1, 3], []), ([0, 1, 2, 3], [2]), ([0, 1, 3], [])],
      '5. ...the ways that stand at each, lit those on another\'s ground and the one placed', got)
got = rm.plan_frames('s', PLAN, most=2)
check([f[0][13:] for f in got[3:5]] == ['one route at a time: 2 placed, 1 to go', 'one route at a time: 1 placed, 0 to go'] and len(got) == 6,
      '5. ...several placings to a frame past the most it may take', [f[0] for f in got])
for text, want in (('1 pair(s) routed, 0 failed, 1 left', '1 pair routed, 0 failed, 1 left'), ('2/2 bus(es) handed on routed, U1->J1 lanes 9/9', '2 of 2 buses handed on routed, U1 to J1 lanes 9 of 9'),
                   ('359 -> 344 corners, 0.67 mm less track; 0 open, 1 DRC: kept', '359 to 344 corners, 0.67 millimetres less track; 0 nets open, 1 rule violation: kept'),
                   ('pour GND on In1.Cu, +3V3 on B.Cu', 'pour GND on inner layer 1, +3V3 on the back'), ('nudge U4 by (-0.02, -0.01) mm', 'nudge U4 by (-0.02, -0.01) millimetres'),
                   ('2 pair net(s) it could not couple (23 track(s), 0 via(s))', '2 pair nets it could not couple (23 tracks, 0 vias)'),
                   ('a patch on each switch node, Net-(D5-A)', 'a patch on each switch node, net D5-A'), ('step 1, planes: route_planes.py', 'step 1, planes: route planes'),
                   ('the board that ships, 1 net open, 0 rule violations', 'the board that ships, 1 net open, 0 rule violations')):
    check(rm.aloud(text) == want, f'5. said aloud: {want}', rm.aloud(text))
try:
    rm.plan_frames('s', dict(PLAN, moments=PLAN['moments'] + [dict(PLAN['moments'][-1], what='mended')]))
    check(False, '5. ...a moment the movie has no picture of is refused')
except ValueError as e:
    check('"mended"' in str(e), '5. ...a moment the movie has no picture of is refused by name', e)
check(rm.step_lines(['/nowhere/x.kicad_pcb'])['x'] == 'X.' and rm.WORDS.keys() >= {'plan', 'route', 'rip', 'restore'}, '5. a step with nothing recorded is named')

# ---- 6. both players, on boards of tracks alone
PCB = '''(kicad_pcb (version 20221018) (generator test) (general (thickness 1.6))
 (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
 (net 0 "") (net 1 "A") (net 2 "B")
 (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))
 (footprint "x:R" (layer "F.Cu") (at {x} 10) (property "Reference" "R1" (at 0 0) (layer "F.SilkS"))
  (pad "1" smd rect (at -1 0) (size 1 1) (layers "F.Cu") (net 1 "A")) (pad "2" smd rect (at 1 0) (size 1 1) (layers "F.Cu") (net 2 "B")))
{copper})
'''
seg = lambda x1, y1, x2, y2, w, n: f' (segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "F.Cu") (net {n}))\n'   # noqa: E731
with tempfile.TemporaryDirectory() as td:
    def write(name, x, *copper):
        p = os.path.join(td, name + '.kicad_pcb')
        open(p, 'w', encoding='utf-8').write(PCB.format(x=x, copper=''.join(copper)))
        return p
    first = write('input', 10, seg(2, 2, 8, 2, 0.2, 1))
    b = [write('step1_move', 11, seg(2, 2, 5, 2, 0.2, 1), seg(5, 2, 8, 2, 0.2, 1)),
         write('step2_route', 11, seg(2, 2, 8, 2, 0.2, 1), seg(2, 15, 20, 15, 0.2, 2)),
         write('step3_rails', 11, seg(2, 2, 8, 2, 0.5, 1), seg(2, 15, 20, 15, 0.2, 2)),
         write('step4_off', 11, seg(2, 2, 8, 2, 0.5, 1))]
    # (step 2's trace: the net laid, ripped and laid again another way than it ends -- its end draws it again)
    json.dump({'layers': ['F.Cu', 'B.Cu'], 'events': [
        {'event': 'plan', 'net': 2, 'net_name': 'B', 'add_s': [[2, 14, 20, 14, 0.2, 0]]},
        {'event': 'rip', 'net': 2, 'net_name': 'B', 'del_s': [[2, 14, 20, 14, 0.2, 0]]},
        {'event': 'route', 'net': 2, 'net_name': 'B', 'add_s': [[2, 13, 20, 13, 0.2, 0]]}], 'plan': PLAN},
        open(os.path.join(td, 'step2_route_routetrace.json'), 'w'))
    want = []
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        for p in b:
            want.append({rm._skey(s) for s in rm._board_copper(parse_kicad_pcb(p))[0].values()})
    shots = []
    shoot0 = rm.shoot
    rm.shoot = lambda m, r, ls, lv, label, hl_s=(), hl_v=(), role='event_new', rips=(), times=1, over=(): shots.append(
        (label, set(ls), len(hl_s), len(rips), len(over)))
    try:
        rm.play_chain(None, b, first)
    finally:
        rm.shoot = shoot0
    ends = [next(s for s in reversed(shots) if s[0].startswith(os.path.basename(p)[:-10])) for p in b]
    check([e[1] for e in ends] == want, '6. 2D: each step ends on its board\'s copper', [e[0] for e in ends])
    said = [s[0] for s in shots]
    check(said[:3] == ['input', 'step1_move: 1 part moved: R1', 'step1_move: the same tracks, in more pieces'], '6. 2D: the first step\'s words', said[:4])
    first_ = said.index('step2_route: 1/3 laid as planned: B')
    check(said[first_ - len(fr):first_] == ['step2_route' + f[0][1:] for f in fr] and [s[4] for s in shots[first_ - len(fr):first_ + 1]] == [1] * (len(fr) + 1),
          '6. 2D: how the plan came about before its first net is laid, its ways over the board, those not laid yet beside the first', said[first_ - 9:first_ + 1])
    check('step2_route: drawn again at its end: B' in said and 'step3_rails: made wider, 1/1: A' in said
          and 'step4_off: taken off, 18.0 mm: B' in said, '6. 2D: redrawn, widened, taken off', said)
    check(not any(r for lb, _s, _h, r, _o in shots if 'step1' in lb or 'step3' in lb), '6. 2D: nothing red where nothing was taken off')

    class Rec:                                     # (the 3D recorder's part of the player: parts by name, a row a shot)
        idx, rows = {'R1': 0}, []

        def copper_shot(self, label, times=1, **_k):
            c = self.cop
            way = {id(r) for _l, rows in c.plan.values() for r in rows}
            alive = {(*r[:5], r[5]) for r in c.segs if r[6] <= c.tick and not 0 <= r[7] < c.tick and id(r) not in way}
            red = [r for r in c.segs if r[7] == c.tick]
            new = [r for r in c.segs if r[6] == c.tick]
            self.rows.append((label, alive, len(new), len(red), dict(getattr(self, 'route_poses', {})), sorted(c.plan),
                              sorted(k for k, (_l, rows) in c.plan.items() if any(r[6] == c.tick for r in rows))))
    rec = Rec()
    rec.cop = route3d.Copper(['F.Cu', 'B.Cu'], [(0, 0), (30, 0), (30, 20), (0, 20)], [])
    route3d.play_chain(rec, rec.cop, b, first)
    key = lambda q: rm._skey(S(*q[:5], layer='F.Cu'))                                 # noqa: E731
    ends = [next(s for s in reversed(rec.rows) if s[0].startswith(os.path.basename(p)[:-10])) for p in b]
    check([{key(q) for q in e[1]} for e in ends] == want, '6. 3D: each step ends on its board\'s copper', [e[0] for e in ends])
    check([r[0] for r in rec.rows] == [lb for k, (lb, *_x) in enumerate(shots)], '6. 3D: the same words as the 2D movie',
          [r[0] for r in rec.rows])
    check(all(r[3] == 0 for r in rec.rows if 'step1' in r[0] or 'step3' in r[0]), '6. 3D: nothing red where nothing was taken off')
    got = [(r[5], r[6], r[3]) for r in rec.rows if ': the plan, ' in r[0]]
    check(got == [(sorted(ways), sorted(lit), 0) for _l, ways, lit, _n in fr], '6. 3D: the plan\'s ways as they stand, lit and never red', got)
    laid = next(r for r in rec.rows if r[0] == 'step2_route: 1/3 laid as planned: B')
    check(laid[5] == [1, 3] and laid[3] == 0 and not rec.cop.plan, '6. 3D: a way goes when its net is laid, the rest at the step\'s end', laid[5])
    check(ends[0][4]['R1'][0] == 11 and rec.rows[0][4]['R1'][0] == 10, '6. 3D: a part a step moved stands where the step put it')

print(f'\n{"FAIL" if fails else "PASS"}: {len(fails)} failure(s)')
sys.exit(1 if fails else 0)
