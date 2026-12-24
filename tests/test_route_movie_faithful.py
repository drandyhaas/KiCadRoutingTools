#!/usr/bin/env python3
"""The routing movie says what a step did, and plays the run that shipped (py_router/route_movie.py, movie3d/route3d.py).

  python3 tests/test_route_movie_faithful.py

What a step changed beyond its router events used to be drawn as rips and new copper alike: a step whose closing passes
only cut its tracks into fewer pieces turned them all red. And an Autorouter run's work folder was played by its files'
names, the tries it did not keep among them. This pins:

1. step_changes: a track cut into other pieces, or narrower, or a via of another size at its place, is no change; one on
   the same line and wider is `wider`; a net that lost and got about as much is `again`, one that only lost `off`, one
   that got copper `laid`, a trimmed stub's end or not;
2. change_frames: what goes and what comes over the frames is the whole difference, and only what is new is lit, only
   what was taken off red;
3. autoroute_boards: the boards behind the one plan.json ships, from any folder, without the tries, with a board made
   between two steps in its place; an unknown --final refused by name; chain_input the run's own input;
4. a step's opening says the parts it moved, the nets it poured and the board moved as a whole, and the copper on screen
   moves with it;
5. route_trace: the copper the run's plan lays before its nets comes first, an event a net, named `plan`, and so does a
   route taken from the plan;
6. the 2D and the 3D player end every step on the copper of that step's board.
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
check(kinds([V(1, 1, 0.5)], [V(1, 1, 0.4)]) == {'same': (1, 1)}, '1. ...and a via of another size at its place')
got = kinds([S(0, 0, 10, 0, 0.2)], [S(0, 0, 4, 0, 0.2), S(4, 0, 10, 0, 0.5)])
check(got == {'same': (1, 1), 'wider': (0, 1)}, '1. a wider piece on the old line is `wider`, the rest the same', got)
check(kinds([S(0, 0, 10, 0)], []) == {'off': (1, 0)}, '1. a net that only lost copper: `off`')
got = kinds([S(0, 0, 10, 0)], [S(0, 0, 0, 3), S(0, 3, 10, 3), S(10, 3, 10, 0)])
check(got == {'again': (1, 3)}, '1. a net drawn another way: `again`', got)
got = kinds([S(0, 0, 1, 0), S(1, 0, 1, 0.5)], [S(0, 0, 1, 0), S(1, 0, 30, 0), V(30, 0)])
check(got == {'laid': (1, 2)}, '1. a net routed, its stub\'s end trimmed: `laid`', got)
got = kinds([S(0, 0, 10, 0, net=1)], [S(0, 0, 10, 0, net=1, layer='B.Cu')])
check(got == {'again': (1, 1)}, '1. the same line on another layer is no `same`', got)

# ---- 2. the frames
pcb = types.SimpleNamespace(nets={i: types.SimpleNamespace(name=n) for i, n in enumerate(('', 'A', 'B', 'C', 'D', 'E'))})
was = [S(0, 0, 5, 0), S(5, 0, 10, 0), S(0, 5, 10, 5, 0.2, 2), S(0, 9, 10, 9, 0.2, 3), S(0, 20, 10, 20, 0.2, 5)]
now = [S(0, 0, 10, 0), S(0, 5, 10, 5, 0.6, 2), S(0, 12, 9, 12, 0.2, 4), S(0, 20, 0, 22, 0.2, 5), S(0, 22, 10, 22, 0.2, 5)]
A, B = keyed(*was), keyed(*now)
fr = rm.change_frames('s', pcb, rm.step_changes(*A, *B), True)
live = dict(A[0])
for _label, went, came, _show in fr:
    for o in went:
        live.pop(rm._skey(o), None)
    live.update({rm._skey(o): o for o in came})
check(set(live) == set(B[0]), '2. the frames together are the whole difference')
check([f[0].split(': ', 1)[1] for f in fr] == ['taken off at its end, 10.0 mm: C', 'drawn again at its end, 2.0 mm longer: E',
                                               'made wider at its end, 1/1: B', 'laid at its end, 1/1: D'], '2. each kind in its words', [f[0] for f in fr])
lit = {o.net_id for _l, went, _c, show in fr for o in show if not any(o is w for w in went)}
check(lit == {2, 4, 5}, '2. lit: the wider, the redrawn and the new; never a track only cut into other pieces', lit)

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
    os.remove(os.path.join(td, 'plan.json'))
    check(len(rm.run_boards(td)) == 8, '3. a folder with no plan.json is played by its files, as before')
    stopped = os.path.join(td, 'x.kicad_pcb.autoroute')
    os.makedirs(stopped)
    open(os.path.join(stopped, 'input.kicad_pcb'), 'w').close()
    check(rm.chain_input(stopped) == os.path.join(stopped, 'input.kicad_pcb'), '3. an Autorouter run that did not finish starts from its input too')

# ---- 4. a step's opening
def board(parts, zones=()):
    return types.SimpleNamespace(footprints={r: types.SimpleNamespace(x=x, y=y, rotation=q, layer='F.Cu') for r, (x, y, q) in parts.items()},
                                 zones=[types.SimpleNamespace(net_id=n, layer=la) for n, la in zones], nets=pcb.nets)


b0 = board({'U1': (10, 10, 0), 'C1': (5, 5, 90), 'C2': (7, 5, 90)}, [(1, 'In1.Cu')])
b1 = board({'U1': (10, 10, 0), 'C1': (5, 5.4, 90), 'C2': (7, 5, 90)}, [(1, 'In1.Cu'), (2, 'In2.Cu')])
b2 = board({'U1': (10.05, 9.975, 0), 'C1': (5.05, 4.975, 90), 'C2': (7.05, 4.975, 90)}, [(1, 'In1.Cu')])
check(rm.step_opening('s', b0, b1, rm.board_shift(b0, b1)) == 's: 1 part moved: C1; poured B', '4. a part moved and a net poured')
check(rm.board_shift(b0, b2) == (0.05, -0.025) and rm.board_shift(b0, b1) is None, '4. the board moved as a whole is told from a part moved',
      rm.board_shift(b0, b2))
check(rm.step_opening('s', b0, b0, None) is None, '4. nothing moved, nothing said')
ls, lv = rm.shifted(*keyed(S(0, 0, 10, 0), V(1, 1)), 0.05, -0.025)
check(kinds(list(ls.values()) + list(lv.values()), [S(0.05, -0.025, 10.05, -0.025), V(1.05, 0.975)]) == {}, '4. the copper on screen moves with it')

# ---- 5. the plan's copper in the trace
pd = types.SimpleNamespace(_route_trace={'layers': ['F.Cu', 'B.Cu'], 'events': []}, nets=pcb.nets)
route_trace.planned(pd, [{'new_segments': [S(0, 0, 1, 0, net=1)], 'new_vias': [V(1, 0, net=1)]}, {'new_segments': [], 'new_vias': [V(3, 3, net=2)]},
                         {'new_segments': [S(4, 0, 5, 0, net=1)], 'new_vias': []}])
route_trace.record(pd, [S(0, 5, 9, 5, net=3)], [], {'net_id': 3, 'by_plan': True}, 'route')
route_trace.record(pd, [S(0, 7, 9, 7, net=4)], [], {'net_id': 4}, 'route')
route_trace.record(pd, [S(0, 5, 9, 5, net=3)], [], {'net_id': 3, 'by_plan': True}, 'rip')
got = [(e['event'], e['net_name'], len(e.get('add_s', ())), len(e.get('add_v', ()))) for e in pd._route_trace['events']]
check(got == [('plan', 'A', 2, 1), ('plan', 'B', 0, 1), ('plan', 'C', 1, 0), ('route', 'D', 1, 0), ('rip', 'C', 0, 0)],
      '5. the plan\'s own copper first, an event a net; a planned route `plan`, any other `route`, a rip a rip', got)
check(rm.event_label('s', 0, 1, 5, pd._route_trace['events'][0]) == 's: 1/5 laid as planned A', '5. and said so')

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
        {'event': 'route', 'net': 2, 'net_name': 'B', 'add_s': [[2, 13, 20, 13, 0.2, 0]]}]},
        open(os.path.join(td, 'step2_route_routetrace.json'), 'w'))
    want = []
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        for p in b:
            want.append({rm._skey(s) for s in rm._board_copper(parse_kicad_pcb(p))[0].values()})
    shots = []
    shoot0 = rm.shoot
    rm.shoot = lambda m, r, ls, lv, label, hl_s=(), hl_v=(), role='event_new', rips=(), times=1: shots.append(
        (label, set(ls), len(hl_s), len(rips)))
    try:
        rm.play_chain(None, b, first)
    finally:
        rm.shoot = shoot0
    ends = [next(s for s in reversed(shots) if s[0].startswith(os.path.basename(p)[:-10])) for p in b]
    check([e[1] for e in ends] == want, '6. 2D: each step ends on its board\'s copper', [e[0] for e in ends])
    said = [s[0] for s in shots]
    check(said[:3] == ['input', 'step1_move: 1 part moved: R1', 'step1_move: the same tracks, in more pieces'], '6. 2D: the first step\'s words', said[:4])
    check('step2_route: drawn again at its end: B' in said and 'step3_rails: made wider, 1/1: A' in said
          and 'step4_off: taken off, 18.0 mm: B' in said, '6. 2D: redrawn, widened, taken off', said)
    check(not any(r for lb, _s, _h, r in shots if 'step1' in lb or 'step3' in lb), '6. 2D: nothing red where nothing was taken off')

    class Rec:                                     # (the 3D recorder's part of the player: parts by name, a row a shot)
        idx, rows = {'R1': 0}, []

        def copper_shot(self, label, times=1, **_k):
            c = self.cop
            alive = {(*r[:5], r[5]) for r in c.segs if r[6] <= c.tick and not 0 <= r[7] < c.tick}
            red = [r for r in c.segs if r[7] == c.tick]
            new = [r for r in c.segs if r[6] == c.tick]
            self.rows.append((label, alive, len(new), len(red), dict(getattr(self, 'route_poses', {}))))
    rec = Rec()
    rec.cop = route3d.Copper(['F.Cu', 'B.Cu'], [(0, 0), (30, 0), (30, 20), (0, 20)], [])
    route3d.play_chain(rec, rec.cop, b, first)
    key = lambda q: rm._skey(S(*q[:5], layer='F.Cu'))                                 # noqa: E731
    ends = [next(s for s in reversed(rec.rows) if s[0].startswith(os.path.basename(p)[:-10])) for p in b]
    check([{key(q) for q in e[1]} for e in ends] == want, '6. 3D: each step ends on its board\'s copper', [e[0] for e in ends])
    check([r[0] for r in rec.rows] == [lb for k, (lb, *_x) in enumerate(shots)], '6. 3D: the same words as the 2D movie',
          [r[0] for r in rec.rows])
    check(all(r[3] == 0 for r in rec.rows if 'step1' in r[0] or 'step3' in r[0]), '6. 3D: nothing red where nothing was taken off')
    check(ends[0][4]['R1'][0] == 11 and rec.rows[0][4]['R1'][0] == 10, '6. 3D: a part a step moved stands where the step put it')

print(f'\n{"FAIL" if fails else "PASS"}: {len(fails)} failure(s)')
sys.exit(1 if fails else 0)
