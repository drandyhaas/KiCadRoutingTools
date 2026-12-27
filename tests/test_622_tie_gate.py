#!/usr/bin/env python3
"""A tie step's own ties that cut another rail's load off its island, or wall a pad in, are answered by the measure
that named them -- one gate for the supply ties and the supply cuts' ties (route_bus._tie_gate, route_bus._cut_ties,
route_bus._supply_ties, field_ties.on_way, field_ties.pieces_of).

  python3 tests/test_622_tie_gate.py

A tie is copper of one rail laid where another rail's pad had its way: a capacitor's tie to its ball's via ran across
the one channel the capacitor beside it had to its own island. The step's grade names that pad. The supply cuts' step
then threw its tie away and tried a finer rung, and the group was routed again whole; the supply ties' step took out
whatever tie had copper within a millimetre of the pad -- which the ties in its way did not -- and threw the whole
pass away.

1. _cut_ties: a tie that cuts another rail's load off its island is kept once that load is tied too, by its own way,
   at the same rung -- no pass, no finer rung;
2. _supply_ties: the same of the pass's ties -- kept, the load they cut tied by its own way;
3. the gate, a load with no way of its own: the ties standing ON THE WAY THE GRADE COUNTED ON go, by the piece -- a
   piece a millimetre and a half off that stands across the way goes, a piece half a millimetre from the pad that
   does not stand on it stays (there is no radius round the pad);
4. ...and a net the route step's plan is left no way: the ties on the way the plan had for it go, the others stay;
5. ...and A SUPPLY PAD THE PLAN IS LEFT NO PLACE FOR A VIA ('NET at REF.PAD'): the ties on the way its via had go, a
   tie of the pad's own rail on that way stays; a pad the plan asked no via before the ties (its pour joined it) has
   no such way, and the tie piece of another rail nearest it goes, that one alone;
6. the supply ties' ask of the route step's plan (plan_boxed_start's `pads`) runs it with the chain's own supply-pad
   settings and hands the pads on beside the nets; asked without `pads`, as every other reader asks, neither;
7. a supply pad the plan names no place for a via, which the ties join to its net by copper (field_ties.
   tied_by_copper, the graders' test), needs none: the pass is kept.
"""
import contextlib
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import field_ties as ft  # noqa: E402
import route_bus as rb  # noqa: E402
from synth import make_net, make_pad, make_pcb  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


V_, X_, S_ = 1, 2, 3
NETS = {V_: make_net(V_, 'V'), X_: make_net(X_, 'X'), S_: make_net(S_, 'S')}
R0 = types.SimpleNamespace(track=0.15, fan_track=0.12, via_size=0.45, via_drill=0.2, name='R0')
R1 = types.SimpleNamespace(track=0.125, fan_track=0.105, via_size=0.3, via_drill=0.15, name='R1')
PADS = {'C1': make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', layers=('B.Cu',)),
        'C2': make_pad(X_, 10.8, 10.0, ref='C2', num='2', net_name='X', layers=('B.Cu',))}
PCB = make_pcb(nets=NETS, footprints={k: types.SimpleNamespace(pads=[p]) for k, p in PADS.items()})
FILL = [['In1.Cu', [[11.0, 9.0], [12.0, 9.0], [12.0, 11.0], [11.0, 11.0]]]]


def grade(cut=(), to=True):
    return {'open': [], 'drc': {'n': 0},
            'walled': dict({'walled': [c.split(' ', 1)[0] for c in cut], 'supply_cut': list(cut),
                            'supply_cut_at': {c: [8.0, 8.0, 12.0, 12.0] for c in cut}},
                           **({'supply_cut_to': {c: FILL for c in cut}} if to else {})),
            'plane_balls': {'off': []}, 'router': {'open': []}}


def T(x1, y1, x2, y2, net=V_, layer='B.Cu'):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': 0.12, 'layer': layer, 'net_id': net}


@contextlib.contextmanager
def scripted(way_of, grades, calls, said, pass_tracks=()):
    """the two steps with their ways, pass, plan check and grade scripted: `way_of` {'REF.PAD': tracks its way lays}
    (a load not in it has none), `grades` per grade asked (past the script: the last again). `calls` gathers
    'way:<loads>', 'pass', 'grade' in order"""
    import copy_board as cb
    cur = [None]
    saved = dict(ss=rb._standing_sizes, la=rb._ladder, ins=rb._installed, pq=rb.parse_kicad_pcb_quiet, bg=rb.board_grade,
                 pb=rb.plan_boxed_start, pk=rb._packs, ps=ft._pass, fd=ft.floors_to_drawn, wy=ft.ways, lay=ft.lay_after,
                 rl=ft.relay, cp=cb.copy_board)

    @contextlib.contextmanager
    def installed(rr):
        prev, cur[0] = cur[0], rr
        try:
            yield
        finally:
            cur[0] = prev

    def fake_ways(board, loads):
        calls.append('way:' + '+'.join(k for k, _b, _f in loads))
        tr = [T(0, 0, 1, 0, net=PADS[k.split('.')[0]].net_id) for k, _b, _f in loads for _i in range(way_of.get(k, 0))]
        return {'tracks': tr, 'vs': [], 'segments': len(tr), 'vias': 0, 'across': {},
                'laid': {k: 1.5 for k, _b, _f in loads if way_of.get(k)},
                'none': {k: 'walled in' for k, _b, _f in loads if not way_of.get(k)}}

    def fake_grade(*a, **k):
        calls.append('grade')
        n_ = sum(1 for c in calls if c == 'grade')
        return grades[min(n_, len(grades)) - 1]

    def fake_pass(field, nets_, pads_, wayouts, **kw):
        calls.append('pass')
        return {'tied': [], 'segments': 0, 'vias': 0, 'exit': 0, 'tracks': [], 'vs': [], 'strayed': 0}

    def fake_plan(path, pads=False):
        ask = lambda: set()        # noqa: E731
        ask.ways = lambda: {}
        ask.pads = lambda: set()
        return ask
    rb._standing_sizes = lambda board, sj_, sizes: (R0, dict(sizes))
    rb._ladder = lambda board, sizes: (R0, 'fab', [R1])
    rb._installed = installed
    rb.parse_kicad_pcb_quiet = lambda path: PCB
    rb.board_grade = fake_grade
    rb.plan_boxed_start = fake_plan
    rb._packs = lambda path, sj_, parts: ([], [])
    ft._pass = fake_pass
    ft.ways = fake_ways
    ft.floors_to_drawn = lambda b, tr, vs: None
    def fake_lay(board, parts, log, packs=(), lanes=(), on_pads=None):
        if on_pads is not None:
            on_pads([PADS['C1']])       # (as field_ties.lay_after calls it: the pads, before its pass)
        return dict(pads=[PADS['C1']], tied=[('C1', '2')], tracks=list(pass_tracks), vs=[], segments=len(pass_tracks),
                    vias=0, secs=0.0, exit=0)
    ft.lay_after = fake_lay
    ft.relay = lambda board, tracks, vs: None
    cb.copy_board = lambda s, d: open(d, 'w').write('(kicad_pcb)\n')
    try:
        yield
    finally:
        (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, rb.plan_boxed_start,
         rb._packs, ft._pass, ft.floors_to_drawn, ft.ways, ft.lay_after, ft.relay, cb.copy_board) = (
            saved[k] for k in ('ss', 'la', 'ins', 'pq', 'bg', 'pb', 'pk', 'ps', 'fd', 'wy', 'lay', 'rl', 'cp'))


# ---- 1. _cut_ties: the lanes cut C1.2 (V); its tie cuts C2.2 (X) off its island
calls, said = [], []
with scripted({'C1.2': 3, 'C2.2': 2}, [grade(cut=('C2.2 (X)',)), grade()], calls, said), tempfile.TemporaryDirectory() as td:
    step_out = os.path.join(td, 'g.kicad_pcb')
    open(step_out, 'w').write('(kicad_pcb)\n')
    got = rb._cut_ties(os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'),
                       {'grade': grade(cut=('C1.2 (V)',)), 'buses': [], 'field': None}, [('U1', 'U2')],
                       lambda *a: said.append(' '.join(str(x) for x in a)), {})
kept = got[2]['cut_ties'] if got is not None else None
check(kept is not None and kept['rung'] == 0 and kept['tracks'] == 5 and calls == ['way:C1.2', 'grade', 'way:C2.2', 'grade'],
      '1. a supply cut\'s tie that cuts ANOTHER RAIL\'S LOAD off its island is kept, that load tied too by its own way, '
      f'at the same rung with no pass -- kept {kept}; {calls}'
      + (' -- NOT KEPT: the tie was thrown away for the load it cut, rung after rung' if kept is None else
         ' -- the tie was thrown away for the load it cut and a finer rung spent' if kept['rung'] else ''))
check(any('C2.2 tied too' in s_ for s_ in said), f'1. ...and the step says so -- {[s_[-150:] for s_ in said][-1:]}')

# ---- 2. _supply_ties: the pass's ties cut C2.2 (X) off its island
calls, said = [], []
far = [T(20, 20, 21, 20), T(21, 20, 22, 20)]          # the pass's ties, nowhere near the pad they cut
with scripted({'C2.2': 2}, [grade(cut=('C2.2 (X)',)), grade()], calls, said, pass_tracks=far), \
        tempfile.TemporaryDirectory() as td:
    step_out = os.path.join(td, 'g.kicad_pcb')
    open(step_out, 'w').write('(kicad_pcb)\n')
    out_b, _js, sj_new = rb._supply_ties(os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'),
                                         {'grade': grade(), 'buses': [], 'field': None}, [('U1', 'U2')],
                                         lambda *a: said.append(' '.join(str(x) for x in a)))
kept = out_b != step_out
check(kept and (sj_new.get('supply_ties') or {}).get('tracks') == 4 and calls == ['grade', 'way:C2.2', 'grade'],
      '2. the supply ties that cut another rail\'s load off its island are kept, that load tied too by its own way -- '
      f'{(sj_new.get("supply_ties") or {}).get("tracks")} tracks; {calls}'
      + ('' if kept else ' -- NOT KEPT: no tie stood within a fixed radius of the pad, and the whole pass was thrown away'))

# ---- 3 and 4. the gate itself
gate = getattr(rb, '_tie_gate', None)
check(gate is not None and not hasattr(rb, 'TIE_REACH'),
      '3. the steps have one gate, and no fixed radius round a pad decides which tie goes'
      + ('' if gate is not None else ' -- route_bus has no _tie_gate') + (' -- TIE_REACH is still there' if hasattr(rb, 'TIE_REACH') else ''))
if gate is not None:
    # C2.2 at (10.8, 10): the way the grade counted on runs on B.Cu from the pad up to (10.8, 12), a via place there
    WAY = dict(runs=[('B.Cu', [(10.8, 10.0 + 0.05 * k) for k in range(41)])], places=[(10.8, 12.0)], half=0.075,
               via=0.45, clearance=0.1, slack=0.1, net=X_)
    across = [T(10.0, 11.5, 10.6, 11.5), T(10.6, 11.5, 11.6, 11.5)]      # V's run across the way, 1.5 mm from the pad
    beside_ = [T(10.3, 9.6, 10.3, 10.4)]                                 # V's stub 0.5 mm from the pad, off the way
    own = [T(10.8, 10.0, 10.8, 10.6, net=X_)]                            # the load's own net's copper along the way
    relaid = []
    import copy_board as cb
    saved = (ft.ways, ft.relay, rb.supply_way, rb.parse_kicad_pcb_quiet, cb.copy_board)
    ft.ways = lambda board, loads: {'tracks': [], 'vs': [], 'laid': {}, 'none': {k: 'walled in' for k, _b, _f in loads}}
    ft.relay = lambda board, tracks, vs: relaid.append((list(tracks), list(vs)))
    rb.supply_way = lambda path, board, key: WAY if key == 'C2.2' else None
    rb.parse_kicad_pcb_quiet = lambda path: PCB
    cb.copy_board = lambda s, d: None
    try:
        tr, vs, told = gate('in', 'base', 'tied', across + beside_ + own, [], grade(cut=('C2.2 (X)',)), grade(), [])
        check(tr == beside_ + own and relaid and relaid[-1][0] == beside_ + own,
              '3. a load with no way of its own: the piece standing across the way the grade counted on goes whole, a '
              'millimetre and a half from the pad; the piece half a millimetre from the pad that is not on the way '
              f'stays, and so does the load\'s own net\'s copper -- left {[(t["start"], t["end"]) for t in tr]}')
        check(any('C2.2' in s_ for s_ in told), f'3. ...and the gate says what it did -- {told}')
        # 4. net S has no way in the plan with the ties; the way the plan had for it runs on F.Cu along y = 5
        relaid.clear()
        plan_way = dict(runs=[('F.Cu', [(0.05 * k, 5.0) for k in range(201)])], places=[], half=0.075, via=0.45,
                        clearance=0.1, slack=0.0)
        on_it = [T(4.0, 4.0, 4.0, 6.0, layer='F.Cu')]            # across the plan's way, on its layer
        under = [T(6.0, 4.0, 6.0, 6.0, layer='B.Cu')]            # across it on another layer: no wall to it
        pcb4 = make_pcb(nets=NETS, footprints={})
        rb.parse_kicad_pcb_quiet = lambda path: pcb4
        tr, vs, told = gate('in', 'base', 'tied', on_it + under, [], grade(), grade(), [], boxed=['S'],
                            ways0={'S': plan_way})
        check(tr == under and any('S' in s_ for s_ in told),
              f'4. a net the plan is left no way: the tie on the way the plan had for it goes, the one on another '
              f'layer stays -- left {[t["layer"] for t in tr]}; {told}')
        # 5. the pad C2.2 (net X) had a via in the plan, its way a short run on B.Cu to a place at (11.4, 10)
        relaid.clear()
        via_way = dict(runs=[('B.Cu', [(10.8 + 0.05 * k, 10.0) for k in range(13)])], places=[(11.4, 10.0)], half=0.075,
                       via=0.45, clearance=0.1, slack=0.0)
        thru = [T(11.4, 9.0, 11.4, 11.0)]                         # V's tie through the via's place
        mine = [T(10.8, 10.0, 11.2, 10.0, net=X_)]                # the pad's own rail's copper on its way
        far = [T(14.0, 9.0, 14.0, 11.0)]                          # V's tie well off it
        rb.parse_kicad_pcb_quiet = lambda path: PCB
        tr, vs, told = gate('in', 'base', 'tied', thru + mine + far, [], grade(), grade(), [], boxed=['X at C2.2'],
                            ways0={'X at C2.2': via_way})
        check(tr == mine + far and any('X at C2.2' in s_ for s_ in told),
              '5. a supply pad the plan is left no place for a via: the tie through the place its via had goes, its '
              f'own rail\'s copper and a tie off the way stay -- left {[(t["net_id"], t["start"]) for t in tr]}; {told}')
        # 5 (cont). the pad had NO way in the plan before the ties -- its pour joined it, and the plan asked it no via
        relaid.clear()
        close = [T(10.5, 9.4, 11.1, 9.4)]                         # V's tie 0.6 mm from the pad C2.2 at (10.8, 10)
        tr, vs, told = gate('in', 'base', 'tied', close + mine + far, [], grade(), grade(), [], boxed=['X at C2.2'],
                            ways0={})
        check(tr == mine + far and any('nearest' in s_ and 'X at C2.2' in s_ for s_ in told),
              '5. ...and a pad the plan asked no via before the ties: the tie piece of another rail nearest the pad '
              f'goes, that one alone -- left {[(t["net_id"], t["start"]) for t in tr]}; {told}')
    finally:
        ft.ways, ft.relay, rb.supply_way, rb.parse_kicad_pcb_quiet, cb.copy_board = saved

# ---- 6. the ask
import inspect  # noqa: E402
import subprocess  # noqa: E402
import threading  # noqa: E402
import chain_after_bus as cab  # noqa: E402
import freed_memory  # noqa: E402
if 'pads' not in inspect.signature(rb.plan_boxed_start).parameters:
    check(False, '6. the supply ties\' ask of the route step\'s plan asks the supply pads\' vias too -- '
                 'plan_boxed_start takes no `pads`: the plan is asked of the nets alone')
else:
    seen = []

    def fake_run(argv, env=None, **k):
        seen.append(dict(env or {}))
        with open(env['KICAD_PLAN_ONLY'], 'w') as f:
            json.dump({'boxed': ['S'], 'taps_boxed': ['X at C2.2'], 'ways': {}}, f)
        return types.SimpleNamespace(returncode=0, stdout='', stderr='')
    import rules as rules6  # noqa: E402
    saved = (subprocess.run, rb.parse_kicad_pcb_quiet, rb._route_grid, rules6.active)
    pcb6 = make_pcb(nets=NETS, footprints={})
    pcb6.zones = []
    pcb6.board_info = types.SimpleNamespace(copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'])
    subprocess.run, rb.parse_kicad_pcb_quiet, rb._route_grid = fake_run, (lambda path: pcb6), (lambda pcb: 0.05)
    rules6.active = lambda: types.SimpleNamespace(track=0.15, via_size=0.45, via_drill=0.2, clearance=0.1)
    try:
        with tempfile.TemporaryDirectory() as td:
            b6 = os.path.join(td, 'b.kicad_pcb')
            open(b6, 'w').write('(kicad_pcb)\n')
            ask = rb.plan_boxed_start(b6, pads=True)
            nets6, pads6 = ask(), ask.pads()
            plain = rb.plan_boxed_start(b6)
            nets0, pads0 = plain(), plain.pads()
        check(nets6 == {'S'} and pads6 == {'X at C2.2'} and 'KICAD_PLAN_TAPS' not in seen[0],
              f'6. asked with `pads`, the plan is made with the supply pads\' vias, as the chain\'s route step makes it, and the pads it '
              f'finds no place for a via come beside the nets -- nets {sorted(nets6)}, pads {sorted(pads6)}')
        check(nets0 == {'S'} and seen[1].get('KICAD_PLAN_TAPS') == '0',
              f'6. ...and asked without, as the other readers ask, of the nets alone, and those are the same -- nets {sorted(nets0)}')
        # (two plans at once: beside one another where the machine has the memory for both, else one after the other, their answers the same)
        now, most, both, room = [], [], threading.Barrier(2), freed_memory.side_by_side

        def slow_run(argv, env=None, **k):
            now.append(1)
            most.append(len(now))
            try:
                both.wait(20 if fits > 1 else 0.3)      # (each waits for the other: alone it waits in vain)
            except threading.BrokenBarrierError:
                both.reset()
            now.pop()
            return fake_run(argv, env=env, **k)
        subprocess.run, got6 = slow_run, {}
        for fits in (2, 1):
            most.clear()
            freed_memory.side_by_side = lambda many, each: fits
            with tempfile.TemporaryDirectory() as td:
                b6 = os.path.join(td, 'b.kicad_pcb')
                open(b6, 'w').write('(kicad_pcb)\n')
                asks = [rb.plan_boxed_start(b6, pads=True) for _ in range(2)]
                got6[fits] = [(a(), a.pads()) for a in asks], max(most)
        check(got6 == {2: ([({'S'}, {'X at C2.2'})] * 2, 2), 1: ([({'S'}, {'X at C2.2'})] * 2, 1)},
              f'6. two plans at once run beside one another where the machine has the memory for both, else one after the other: {got6}')
    finally:
        subprocess.run, rb.parse_kicad_pcb_quiet, rb._route_grid, rules6.active = saved
        freed_memory.side_by_side = room

# ---- 7. a supply pad the plan names no place for a via that THE TIES JOIN TO ITS NET needs none: the pass is kept
# (the plan asks a via of a pad joined to nothing, and read a tie ending off its via's centre as joining nothing)
calls, said = [], []
with scripted({}, [grade(), grade()], calls, said, pass_tracks=[T(20, 20, 21, 20)]), \
        tempfile.TemporaryDirectory() as td:
    def plan7(path, pads=False):
        tied_ = path.endswith('.ties.kicad_pcb')
        ask = lambda: set()        # noqa: E731
        ask.ways = lambda: {}
        ask.pads = (lambda: {'V at C1.2'}) if tied_ else (lambda: set())
        return ask
    rb.plan_boxed_start = plan7
    saved7 = ft.tied_by_copper
    ft.tied_by_copper = lambda board, pads, bare_nets=(): {(p_.component_ref, p_.pad_number) for p_ in pads}
    try:
        step_out = os.path.join(td, 'g.kicad_pcb')
        open(step_out, 'w').write('(kicad_pcb)\n')
        out7, _js7, sj7 = rb._supply_ties(os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'),
                                          {'grade': grade(), 'buses': [], 'field': None}, [('U1', 'U2')],
                                          lambda *a: said.append(' '.join(str(x) for x in a)))
    finally:
        ft.tied_by_copper = saved7
check(out7 != step_out and not any('no place for the via' in s_ for s_ in said),
      '7. a supply pad the plan names no place for a via on the tied board, which the ties join to its net by copper, '
      f'needs none: the pass is kept -- {[s_[-160:] for s_ in said][-1:]}')

print(f'{"FAILED: " + str(len(fails)) if fails else "ALL PASS"}')
sys.exit(1 if fails else 0)
