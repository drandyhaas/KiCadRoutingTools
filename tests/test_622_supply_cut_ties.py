#!/usr/bin/env python3
"""The supply cuts tied where they stand, before the fab escalation (route_bus.cuts_first, route_bus._cut_ties,
route_bus._cut_box, field_ties._pass's `local` mode and its ties through a pad's own copper, field_ties.floors_to_drawn).

  python3 tests/test_622_supply_cut_ties.py

A group whose grade fails on nothing but supply loads its lanes cut off their island has them tied in place -- at the
sizes it stands at, then at each finer rung for those ties alone -- and stands when the board then grades clean,
instead of being routed again whole a rung down.

1. cuts_first: the cut loads of a grade that fails on them alone; None where a net is open, a router net is open, a
   violation stands, a plane ball is off its pour, a ball is walled in for another reason, or nothing is cut;
2. _pass's keep: a piece that meets the copper already on a target pad (a via in the pad, the run from it) ties the
   pad as one ending in it does; with `local`, a piece in the boxes that reaches no pad is kept as well, one outside
   them is not; without `local`, it is not;
3. floors_to_drawn: the project's minimums lowered to the smallest copper laid, never raised; nothing written where
   nothing is lower;
4. _cut_box: the box covers the load's piece -- its pads, copper and fill -- grown by its distance to the balls' piece,
   a via with its clearance and a grid step, so it reaches into that piece;
5. _cut_ties: kept at the standing sizes when the board grades clean (the project untouched); a finer rung tried, its
   minimums lowered, when the first grades not clean; a try that lays nothing is not graded; every try graded at the
   sizes the group stands at, whatever rung its ties were laid at; None when no try is clean, and None without a pass
   when the grade fails on something else.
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
from kicad_parser import BoardInfo  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def grade(open_=(), drc=0, walled=('C1.2',), cut=('C1.2 (V)',), off=(), router_open=()):
    return {'open': list(open_), 'drc': {'n': drc},
            'walled': {'walled': list(walled), 'supply_cut': list(cut),
                       'supply_cut_at': {c: [8.0, 8.0, 12.0, 12.0] for c in cut}},
            'plane_balls': {'off': list(off)}, 'router': {'open': list(router_open)}}


# ---- 1. cuts_first
check(rb.cuts_first({'grade': grade()}) == ['C1.2 (V)'], '1. a grade that fails on the cut loads alone: the loads')
check(rb.cuts_first({'grade': grade(open_=['/A'])}) is None, '1. a net open: None')
check(rb.cuts_first({'grade': grade(router_open=['/R'])}) is None, '1. a router net open: None')
check(rb.cuts_first({'grade': grade(drc=1)}) is None, '1. a violation: None')
check(rb.cuts_first({'grade': grade(off=['U1.A1'])}) == ['C1.2 (V)'], '1. a plane ball on no pour beside them: the loads all the same (the escalation has no answer to it)')
check(rb._clean_grade(grade(walled=(), cut=(), off=['U1.A1']), before=grade(off=['U1.A1'])) and not rb._clean_grade(grade(walled=(), cut=(), off=['U1.A1', 'U1.A2']), before=grade(off=['U1.A1']))
      and not rb._clean_grade(grade(walled=(), cut=(), off=['U1.A1'])), '1. ...and clean once they are tied, with that ball as it was; not with another off its pour, nor where none was before')
check(rb.cuts_first({'grade': grade(walled=('C1.2', 'U1.B2'))}) is None, '1. a ball walled in for another reason: None')
check(rb.cuts_first({'grade': grade(walled=(), cut=())}) is None, '1. nothing cut: None')
check(rb.cuts_first({'grade': None}) is None and rb.cuts_first({}) is None, '1. no grade: None')

# ---- 2. _pass's keep
V_, X_ = 1, 2
nets = {V_: make_net(V_, 'V'), X_: make_net(X_, 'X')}
pad = make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', size_x=0.5, size_y=0.5, layers=('B.Cu',))
old_segs = [make_seg(10.0, 10.0, 10.5, 9.5, layer='F.Cu', net_id=V_, width=0.12)]      # the via's run to a ball
old_vias = [make_via(10.0, 10.0, net_id=V_, size=0.3, drill=0.15)]                    # a via in the pad
through = make_seg(10.5, 9.5, 11.5, 9.5, layer='F.Cu', net_id=V_, width=0.12)          # meets the run: no pad
local = make_seg(12.0, 11.0, 12.5, 11.0, layer='In1.Cu', net_id=V_, width=0.12)        # meets nothing, in the box
far = make_seg(30.0, 30.0, 31.0, 30.0, layer='In1.Cu', net_id=V_, width=0.12)          # outside the box
other = make_seg(11.0, 11.0, 11.5, 11.0, layer='F.Cu', net_id=X_, width=0.12)          # another net's
info = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'])
A = make_pcb(nets=nets, segments=old_segs, vias=old_vias, board_info=info)
B = make_pcb(nets=nets, segments=old_segs + [through, local, far, other], vias=old_vias, board_info=info)
laid = []


def run_pass(**kw):
    """field_ties._pass on A, route.py's output B -- the parse, the writer and route.py itself stubbed"""
    import kicad_writer
    import protected_nets
    import ship_vias
    import rules
    saved = (ft._load, ft.subprocess.run, kicad_writer.add_tracks_and_vias_to_pcb,
             protected_nets.persist_protected_nets, ship_vias.stamp, rules.active)
    del laid[:]

    def load(path):
        return B if path.endswith('tied.kicad_pcb') else A

    def run(argv, **_k):
        with open(argv[argv.index('--output') + 1], 'w') as f:
            f.write('(kicad_pcb)\n')
        return types.SimpleNamespace(returncode=0, stdout='', stderr='')

    def write(src, dst, tracks, vias, *_a, **_k):
        if src == dst:
            laid.append((tracks, vias))
    ft._load, ft.subprocess.run, kicad_writer.add_tracks_and_vias_to_pcb = load, run, write
    protected_nets.persist_protected_nets = lambda *a, **k: None
    ship_vias.stamp = lambda *a, **k: None
    rules.active = lambda: types.SimpleNamespace(grid=0.025, fan_track=0.12, clearance=0.1, via_size=0.3,
                                                 via_drill=0.15)
    try:
        with tempfile.TemporaryDirectory() as td:
            field = os.path.join(td, 'field.kicad_pcb')
            open(field, 'w').write('(kicad_pcb)\n')
            return ft._pass(field, ['V'], [pad], (), **kw)
    finally:
        (ft._load, ft.subprocess.run, kicad_writer.add_tracks_and_vias_to_pcb,
         protected_nets.persist_protected_nets, ship_vias.stamp, rules.active) = saved


def kept_ends():
    return sorted((t['start'], t['end']) for tracks, _v in laid for t in tracks)


got = run_pass()
check(got['tied'] == [('C1', '2')] and kept_ends() == [((10.5, 9.5), (11.5, 9.5))],
      f'2. a piece meeting the copper on the pad ties the pad, and only it is kept -- {got["tied"]} {kept_ends()}')
got = run_pass(within=[(8.0, 8.0, 13.0, 13.0)], local=True)
check(kept_ends() == [((10.5, 9.5), (11.5, 9.5)), ((12.0, 11.0), (12.5, 11.0))] and got['strayed'] == 1,
      f'2. local: the piece in the box that reaches no pad kept too, the one outside it not -- {kept_ends()} '
      f'strayed {got["strayed"]}')
got = run_pass(within=[(8.0, 8.0, 13.0, 13.0)])
check(kept_ends() == [((10.5, 9.5), (11.5, 9.5))], f'2. not local: a piece that reaches no pad is not kept -- '
      f'{kept_ends()}')
check(all(t['net_id'] == V_ for tracks, _v in laid for t in tracks), '2. another net\'s new copper is never kept')

# ---- 3. floors_to_drawn
with tempfile.TemporaryDirectory() as td:
    brd = os.path.join(td, 'b.kicad_pcb')
    pro = os.path.join(td, 'b.kicad_pro')
    rules0 = {'min_via_diameter': 0.45, 'min_via_annular_width': 0.1, 'min_through_hole_diameter': 0.2,
              'min_track_width': 0.1}
    json.dump({'board': {'design_settings': {'rules': dict(rules0)}}}, open(pro, 'w'))
    r = ft.floors_to_drawn(brd, [{'width': 0.12}], [{'size': 0.3, 'drill': 0.15}])
    now = json.load(open(pro))['board']['design_settings']['rules']
    check(r is not None and now == {'min_via_diameter': 0.3, 'min_via_annular_width': 0.075,
                                    'min_through_hole_diameter': 0.15, 'min_track_width': 0.1},
          f'3. the via minimums lowered to the via laid, the track minimum not raised to the wider track -- {now}')
    check(ft.floors_to_drawn(brd, [{'width': 0.2}], [{'size': 0.45, 'drill': 0.2}]) is None,
          '3. nothing lower than the project: nothing written')
    check(ft.floors_to_drawn(os.path.join(td, 'none.kicad_pcb'), [{'width': 0.05}], []) is None,
          '3. no project beside the board: None')

# ---- 4. _cut_box
load = make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', size_x=0.4, size_y=0.4, layers=('B.Cu',))
clusters = [{'pads': [load], 'points': [(10.0, 10.0, 'B.Cu'), (10.4, 10.0, 'F.Cu')], 'islands': [0]},
            {'pads': [], 'points': [], 'islands': [1]}]
il = [('In6.Cu', [(9.8, 9.8), (10.6, 9.8), (10.6, 10.2), (9.8, 10.2)]),
      ('In6.Cu', [(12.0, 9.0), (14.0, 9.0), (14.0, 11.0), (12.0, 11.0)])]
r_ = types.SimpleNamespace(via_size=0.3, clearance=0.1, grid=0.025)
box = rb._cut_box(load, clusters, il, [il[1][1]], r_)
g = 1.4 + 0.3 + 0.1 + 0.05
want = [round(9.8 - g, 3), round(9.8 - g, 3), round(10.6 + g, 3), round(10.2 + g, 3)]
check(box == want, f'4. the load\'s piece grown by its distance to the balls\' piece, a via, its clearance and a grid '
      f'step -- {box} (want {want})')
check(box[2] > 12.0, '4. ...so it reaches into the balls\' piece')

# ---- 5. _cut_ties
R0 = types.SimpleNamespace(track=0.15, fan_track=0.12, via_size=0.45, via_drill=0.2, name='R0')
R1 = types.SimpleNamespace(track=0.125, fan_track=0.105, via_size=0.3, via_drill=0.15, name='R1')
R2 = types.SimpleNamespace(track=0.1, fan_track=0.1, via_size=0.25, via_drill=0.15, name='R2')
board_pcb = make_pcb(nets=nets, footprints={'C1': types.SimpleNamespace(pads=[pad])})


def cut_ties(sj, passes, grades):
    """_cut_ties with the pass and the grade scripted per try: `passes` [(tracks, vias)], `grades` [grade]. Returns
    (its result, the rungs whose rules each pass ran under, the floors lowered [the rung of the pass before], the
    grades asked [the rung of the pass before]); `under` is the rules each grade ran under"""
    import copy_board as cb
    ran, floors, asked = [], [], []
    del under[:]
    cur = [None]
    saved = (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, ft._pass,
             ft.floors_to_drawn, cb.copy_board)

    @contextlib.contextmanager
    def installed(rr):
        prev, cur[0] = cur[0], rr
        try:
            yield
        finally:
            cur[0] = prev

    def fake_pass(field, nets_, pads_, wayouts, **kw):
        ran.append(cur[0].name)
        t, v = passes[len(ran) - 1]
        return {'tied': [('C1', '2')] if t or v else [], 'segments': t, 'vias': v, 'exit': 0,
                'tracks': [{'width': cur[0].fan_track}] * t, 'vs': [{'size': cur[0].via_size,
                                                                     'drill': cur[0].via_drill}] * v, 'strayed': 0}

    def fake_grade(*a, **k):
        asked.append(ran[-1])
        under.append(cur[0].name if cur[0] is not None else None)
        return grades[len(asked) - 1]
    rb._standing_sizes = lambda board, sj_, sizes: (R0, dict(sizes))
    rb._ladder = lambda board, sizes: (R0, 'fab', [R1, R2])
    rb._installed = installed
    rb.parse_kicad_pcb_quiet = lambda path: board_pcb
    rb.board_grade = fake_grade
    ft._pass = fake_pass
    ft.floors_to_drawn = lambda b, tr, vs: floors.append(ran[-1])
    cb.copy_board = lambda s, d: open(d, 'w').write('(kicad_pcb)\n')
    try:
        with tempfile.TemporaryDirectory() as td:
            step_out = os.path.join(td, 'g.kicad_pcb')
            open(step_out, 'w').write('(kicad_pcb)\n')
            got_ = rb._cut_ties(os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'), sj,
                                [('U1', 'U2')], lambda *a: None, {})
            if got_ is not None:
                got_ = (os.path.basename(got_[0]), os.path.basename(got_[1]), got_[2],
                        json.load(open(got_[1]))['cut_ties'] == got_[2]['cut_ties'])
            return got_, ran, floors, asked
    finally:
        (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, ft._pass,
         ft.floors_to_drawn, cb.copy_board) = saved


under = []
clean = grade(walled=(), cut=())
sj0 = {'grade': grade(), 'buses': [], 'field': None}
got, ran, floors, asked = cut_ties(sj0, [(3, 0)], [clean])
check(got is not None and got[:2] == ('g.cuts.kicad_pcb', 'g.cuts.summary.json') and got[2]['grade'] == clean
      and got[2]['cut_ties']['rung'] == 0 and got[3] and ran == ['R0'] and floors == [],
      f'5. clean at the standing sizes: kept, the summary written with the new grade, the project untouched -- '
      f'{got and got[2].get("cut_ties")} {ran} {floors}')
got, ran, floors, asked = cut_ties(sj0, [(3, 0), (2, 1)], [grade(), clean])
check(got is not None and got[2]['cut_ties']['rung'] == 1 and ran == ['R0', 'R1'] and floors == ['R1'],
      f'5. not clean at its own sizes: the next rung for the ties alone, its minimums lowered -- {ran} {floors}')
check(under == ['R0', 'R0'],
      f'5. each try graded at the sizes the group stands at, the finer rung\'s ties too -- {under}')
got, ran, floors, asked = cut_ties(sj0, [(0, 0), (2, 0), (1, 0)], [grade(), grade()])
check(got is None and ran == ['R0', 'R1', 'R2'] and asked == ['R1', 'R2'],
      f'5. a try that lays nothing is not graded; no try clean: None -- {ran} {asked}')
got, ran, floors, asked = cut_ties({'grade': grade(open_=['/A']), 'buses': []}, [], [])
check(got is None and ran == [], '5. a grade that fails on something else: None, no pass run')

print(f'{"all checks passed" if not fails else f"{len(fails)} FAILED"}')
sys.exit(1 if fails else 0)
