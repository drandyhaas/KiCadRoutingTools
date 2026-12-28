#!/usr/bin/env python3
"""The shared vias of chips on both faces hold the board's rules, and are part of their nets' routes (#2143).

  python3 tests/test_2143_mirror_rules.py

1. Through route.py, on two mirrored pairs whose board has a rule of every kind: a width for the bus outside and another inside, a larger
   via, a net class with a clearance of its own, a net that may have no via, one that may not run inside. What is laid keeps each of them,
   no via is laid for a net that may have none, and KiCad finds nothing.
2. Parts in a region with a clearance of its own are left to the router.
3. What was laid is part of the plan's route of its net, or that route where it joins the net by itself, and stands on the board once;
   of a net the plan does not take, of the route the search finds, and then no more in the run's own lists.
4. Taken up to make room for another, the net starts again from those of its shared vias that still have room, in the queue of such nets
   and in the taps' phase. Its new route has them and stands on the board once; where no way is found, its old one does.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import types
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import mirror_pads as MP  # noqa: E402
from run_utils import evidence, tool  # noqa: E402
from test_2143_mirror_bus import CX, PAIR_DX, RULES, board  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=''):
    N[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got == '' else f' -- got {got}'))
    if not ok:
        BAD.append(what)


DRU = """(version 1)
(rule "outside" (layer outer) (condition "A.NetClass == 'BUS'") (constraint track_width (min 0.2mm) (max 0.2mm)))
(rule "inside" (layer inner) (condition "A.NetClass == 'BUS'") (constraint track_width (min 0.15mm) (max 0.15mm)))
(rule "via" (condition "A.Type == 'Via' && A.NetClass == 'BUS'") (constraint via_diameter (min 0.7mm)))
(rule "hole" (condition "A.Type == 'Via' && A.NetClass == 'BUS'") (constraint hole_size (min 0.35mm)))
(rule "no via" (condition "A.NetName == 'BUS4_0'") (constraint disallow via))
"""


def routed(d, name, dru, *more):
    """(the board route.py writes of the two pairs under those rules, what it said, KiCad's findings or None)"""
    path = os.path.join(d, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board())
    with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
        f.write(dru)
    q = RULES
    cls = dict(clearance=q['clearance'], track_width=q['track'], via_diameter=q['via'], via_drill=q['drill'])
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_via_diameter': 0.4, 'min_through_hole_diameter': 0.2,
                                                           'min_copper_edge_clearance': 0.3, 'min_hole_clearance': 0.1, 'min_hole_to_hole': 0.2}}},
                   'net_settings': {'classes': [dict(cls, name='Default'), dict(cls, name='BUS', clearance=0.18)],
                                    'netclass_patterns': [{'netclass': 'BUS', 'pattern': 'BUS*'}]}}, f)
    out = path[:-10] + '_out.kicad_pcb'
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), path, out, '--nets', '*', '--layers', 'F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu', *more],
                       capture_output=True, text=True, encoding='utf-8', cwd=ROOT)
    from kicad_parser import parse_kicad_pcb
    from kicad_oracle import find_kicad_cli
    pcb, cli = parse_kicad_pcb(evidence(out, r.stdout[-1500:] + r.stderr[-1500:])), find_kicad_cli(warn=False)
    if not cli:
        return pcb, r.stdout, None
    rep = out + '.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '--output', rep, out], capture_output=True, timeout=300)
    with open(evidence(rep, 'KiCad'), encoding='utf-8') as f:
        q = json.load(f)
    return pcb, r.stdout, sorted({v['type'] for v in q['violations'] if v['type'] in KINDS})


KINDS = {'clearance', 'shorting_items', 'tracks_crossing', 'track_width', 'via_diameter', 'drill_out_of_range', 'items_not_allowed', 'hole_clearance', 'hole_to_hole',
         'annular_width', 'copper_edge_clearance'}


def of_every_kind():
    with tempfile.TemporaryDirectory(prefix='t_mirror_') as d:
        pcb, said, found = routed(d, 'rules', DRU)
        name = {i: n.name for i, n in pcb.nets.items()}
        bus = lambda its: [o for o in its if name.get(o.net_id, '').startswith('BUS')]          # noqa: E731
        laid = [ln for ln in said.splitlines() if ln.startswith('Mirrored parts: ')]
        check('1. shared vias are laid for the nets that may have them', len(laid) == 1 and laid[0].endswith(' for 9 net(s)'), laid)
        widths = {(s.layer.startswith('In'), round(s.width, 3)) for s in bus(pcb.segments)}
        check('1. each layer has its own width', widths == {(False, 0.2), (True, 0.15)}, widths)
        check('1. their vias are as large as the rules ask', {(v.size, v.drill) for v in bus(pcb.vias)} == {(0.7, 0.35)}, {(v.size, v.drill) for v in bus(pcb.vias)})
        check('1. the net that may have no via has none', not [v for v in pcb.vias if name[v.net_id] == 'BUS4_0'])
        check('1. KiCad finds nothing' + (' (not asked: no kicad-cli)' if found is None else ''), not found, found)
        shared = {}
        for v in bus(pcb.vias):
            shared.setdefault(name[v.net_id], []).append(v)
        middle = [n for n, vs in shared.items() if len({i for i in (0, 1) for v in vs if abs(v.x - CX - i * PAIR_DX) < 1.5}) == 2]
        check('1. ...and most nets have one in the middle of each pair', len(middle) >= 7, {n: len(v) for n, v in shared.items()})
        region = f"""(version 1)
(rule "under the chips" (condition "A.insideCourtyard('U1')") (constraint clearance (min 0.3mm)))
"""
        from area_clearance import AreaClearance  # noqa: F401  (the reader this rule goes through)
        text = board().replace('(property "Reference" "U1"', f'(fp_rect (start {-6} {-4}) (end {6} {4}) (stroke (width 0.05) (type default)) (fill none) (layer "F.CrtYd"))\n(property "Reference" "U1"', 1)
        globals()['board'], was = (lambda **k: text), board
        try:
            _pcb, said, found = routed(d, 'region', region)
        finally:
            globals()['board'] = was
        check('2. parts in a region with a clearance of its own are left to the router', 'Mirrored parts' not in said and not found, (found, [ln for ln in said.splitlines() if 'Mirrored' in ln]))


EVERY = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def laid(d, name):
    """(the two pairs with what is laid for them, the configuration it is laid by, the vias, the tracks)"""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    path = os.path.join(d, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board())
    c = GridRouteConfig(track_width=0.18, clearance=0.1, via_size=0.6, via_drill=0.3, grid_step=0.1, layers=EVERY, max_rip_up_count=0)
    pcb = parse_kicad_pcb(path)
    return (pcb, c, *MP.lay_mirror_pads(pcb, c, [i for i in pcb.nets if i]))


def part_of_the_routes():
    with tempfile.TemporaryDirectory(prefix='t_mirror_') as d:
        pcb, c, vias, segs = laid(d, 'plain')
        ids = {n.name: i for i, n in pcb.nets.items()}
        of = lambda its, n: [o for o in its if o.net_id == ids[n]]                                # noqa: E731
        more = types.SimpleNamespace(net_id=ids['BUS0_0'])
        c._planned_routes, c._planned_parts = {ids['BUS0_0']: {'new_segments': [more], 'new_vias': [], 'path': [(0, 0, 0)]}}, {}
        # (one net is not joined by what was laid: its trunk was refused)
        cut = [s for s in of(segs, 'BUS1_0') if s.layer.startswith('In')]
        segs = [s for s in segs if not any(s is x for x in cut)]
        pcb.segments[:] = [s for s in pcb.segments if not any(s is x for x in cut)]
        run_vias, run_segs = [], []
        MP.into_the_plan(pcb, c, vias, segs, run_vias, run_segs)
        plan = c._planned_routes[ids['BUS0_0']]
        check("3. the plan's route of a net has them, before its own", plan['new_segments'] == of(segs, 'BUS0_0') + [more] and plan['new_vias'] == of(vias, 'BUS0_0') and len(plan['new_vias']) == 2)
        whole = c._planned_routes.get(ids['BUS2_0'], {})
        check('3. a net they join by themselves is routed by them', whole.get('new_vias') == of(vias, 'BUS2_0') and whole.get('planned') and len(whole['path']) > 2, whole)
        check("3. ...and they stand on the board no more: the run lays the plan's routes", not of(pcb.vias, 'BUS0_0') and not of(pcb.segments, 'BUS2_0'))
        check('3. a net that is neither keeps them there', of(pcb.vias, 'BUS1_0') == of(vias, 'BUS1_0') == run_vias and of(pcb.segments, 'BUS1_0') == run_segs and not c._planned_parts)
        state, result = types.SimpleNamespace(config=c, pcb_data=pcb, all_swap_vias=run_vias, all_swap_segments=run_segs), {'new_segments': [more], 'new_vias': []}
        gone = pcb.segments.pop(pcb.segments.index(run_segs[0]))          # (a stub the search left unused and the run trimmed)
        want = [s for s in of(segs, 'BUS1_0') if s is not gone]
        MP.into_the_route(state, ids['BUS1_0'], result)
        check('3. ...till its search has found a route: then they are part of that, what is left of them', result['new_segments'] == want + [more] and result['new_vias'] == of(vias, 'BUS1_0'))
        check("3. ...and in the run's lists no more", not run_vias and not run_segs)
        again = {'new_segments': [more], 'new_vias': []}
        MP.into_the_route(state, ids['BUS1_0'], again)
        MP.into_the_route(state, ids['D0_5_0'], again)
        check('3. ...once, and no other net has any', again == {'new_segments': [more], 'new_vias': []})
        mark = pcb._copper_epoch
        MP.lay_again(state, ids['BUS2_0'])
        back = of(pcb.vias, 'BUS2_0') == of(vias, 'BUS2_0') == run_vias and pcb._copper_epoch > mark
        mark = pcb._copper_epoch
        MP.into_the_route(state, ids['BUS2_0'], None)
        check('3. laid again they stand in both, with no route in neither, and whoever keeps a reading of the board is told', back and not of(pcb.vias, 'BUS2_0')
              and not of(pcb.segments, 'BUS2_0') and not run_vias and not run_segs and pcb._copper_epoch > mark)


def taken_up(d, where, crossed):
    """(board, state, the net, its route before, the shared vias it had, the trunk) after one net of the two pairs was taken up and routed
    again by the loop `where`; `crossed`: another net's track has come to lie across its trunk, else no way is found"""
    import phase3_routing as P3
    import reroute_loop as RL
    from kicad_parser import Segment
    from obstacle_map import build_base_obstacle_map
    from routing_state import create_routing_state
    pcb, c, vias, segs = laid(d, where + str(crossed))
    ids, run_vias, run_segs = {n.name: i for i, n in pcb.nets.items()}, [], []
    MP.into_the_plan(pcb, c, vias, segs, run_vias, run_segs)
    nid = ids['BUS1_0']
    old = c._planned_routes[nid]                                          # (off the board, as after a rip)
    trunk = [s for s in old['new_segments'] if s.layer.startswith('In')]
    if crossed:
        s = trunk[len(trunk) // 2]
        x, y = (s.start_x + s.end_x) / 2, (s.start_y + s.end_y) / 2
        pcb.segments.append(Segment(start_x=x, start_y=y - 0.4, end_x=x, end_y=y + 0.4, width=0.18, layer=s.layer, net_id=ids['D0_5_0']))
    base = build_base_obstacle_map(pcb, c, [nid])
    state = create_routing_state(pcb, c, [nid], base, None, 0.0, None, {nid}, 1, all_swap_vias=run_vias, all_swap_segments=run_segs)
    state.layer_map = {n: i for i, n in enumerate(EVERY)}
    pcb._rip_saved = {nid: (old, [nid], True)}
    mod, none = (RL if where == 'queue' else P3), lambda *a, **k: {'failed': True, 'iterations': 0}
    with mock.patch.object(mod, 'route_multipoint_main', mod.route_multipoint_main if crossed else none), \
            mock.patch.object(mod, 'route_net_with_obstacles', mod.route_net_with_obstacles if crossed else none), contextlib.redirect_stdout(io.StringIO()):
        if where == 'queue':
            state.reroute_queue = [('single', 'BUS1_0', nid)]
            RL.run_reroute_loop(state)
        else:
            P3._reroute_phase3_ripped_nets([(nid, old, [nid], True)], pcb, c, state, state.routed_net_ids, state.remaining_net_ids, {nid}, state.routed_net_paths,
                                           state.routed_results, {}, state.results, state.track_proximity_cache, state.layer_map, base, None)
    return pcb, state, nid, old, [v for v in vias if v.net_id == nid], trunk


def comes_back():
    from check_connected import check_net_connectivity
    ids = lambda its: sorted(map(id, its))                                                       # noqa: E731
    with tempfile.TemporaryDirectory(prefix='t_mirror_') as d:
        for where in ('queue', 'taps'):
            pcb, state, nid, old, shared, trunk = taken_up(d, where, True)
            route = state.routed_results.get(nid) or {'new_segments': [], 'new_vias': []}
            S, V = [s for s in pcb.segments if s.net_id == nid], [v for v in pcb.vias if v.net_id == nid]
            check(f'4. {where}: it starts again from its shared vias, but for the trunk another now crosses', len(shared) == 2 and set(ids(shared)) <= set(ids(V)) and not set(ids(trunk)) & set(ids(S)))
            check(f'4. {where}: and is whole', check_net_connectivity(nid, S, V, pcb.pads_by_net[nid], [], pcb_data=pcb)['connected'] and len(S) > len(old['new_segments']) - len(trunk))
            check(f'4. {where}: all of it is its route, once', ids(S) == ids(route['new_segments']) and ids(V) == ids(route['new_vias']) and not state.all_swap_vias and not state.all_swap_segments
                  and [r for r in state.results if r is route] == [route])
            pcb, state, nid, old, shared, trunk = taken_up(d, where, False)
            S, V = [s for s in pcb.segments if s.net_id == nid], [v for v in pcb.vias if v.net_id == nid]
            check(f'4. {where}: with no way found its old route stands again, once', ids(S) == ids(old['new_segments']) and ids(V) == ids(old['new_vias']) and not state.all_swap_vias
                  and state.routed_results.get(nid) is old)


of_every_kind()
part_of_the_routes()
comes_back()
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
