#!/usr/bin/env python3
"""Which nets' routes of a run a TRANSACTION may move (protected_nets.exchange_refusal): the rescue's gap exchange
and the cut-piece repair of a pour ask another net's route of the run to move out of the way.

  python3 tests/test_exchange_lift_rule.py

The rule: a net with no protection reason is lifted; a route the run's plan kept (PLANNED) is lifted; a net the bus
step recorded as 'bus' is lifted only when the net has a pour (the bus step tapped or poured it, its own copper of the
net is input copper no transaction takes) -- and never with locked copper, where 'locked' is the reason. Every
other reason refuses: a bus lane (its copper is locked), a router bus's member ('router bus'), a routed diff pair, a
length-matched group, a user reason, a 'bus' net with no pour. A `sense:` group (#1279) holds its own tracks alone: the rest of its net, a
supply's routes to its loads, is lifted.

Then the rescue reads it: a gap walled by a lane net's route and by a router-bus member's route is not opened by the
exchange, and one walled by a poured 'bus' net's route is. And the cut-piece repair of a pour reads it through
pour_cut_exchange.movable_copper: of this run's copper, only a lifted net's, never copper the step was handed and
never locked copper.

And on a real route: the #1763 QFN, eight nets from its top row to its bottom row at grid 0.1, under a 0.28 rule.
Without the exchange the step ends 7/8, one net walled in by the others' routes of the same run; the exchange moves
them and the step ends 8/8.

Checks 1-9 fail on a tree without exchange_refusal; 10-12 on one whose rescue has no gap exchange (10 and 11 are
controls there, and fail on one whose exchange ignores the rule); 13 on one without pour_cut_exchange; 14 on one
whose rescue has no gap exchange.
"""
import contextlib
import io
import os
import sys
from types import SimpleNamespace

os.environ['KICAD_PLAN_TOGETHER'] = '0'     # (what is moved for a net the search walled in)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo, Zone                                  # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                  # noqa: E402

BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def rule_board():
    nets = {i: make_net(i, n) for i, n in enumerate(
        ['', 'LANE', 'RBUS', 'PBUS', 'BBUS', 'PLAN', 'FREE', 'PAIR', 'LEN', 'USR', 'SENS'], start=0) if i}
    segs = [make_seg(0, 0, 1, 0, layer='F.Cu', net_id=1, width=0.15)]
    segs[0].locked = True
    zones = [Zone(net_id=3, net_name='PBUS', layer='B.Cu', clearance=0.2, min_thickness=0.2,
                  polygon=[(0, 0), (5, 0), (5, 5), (0, 5)])]
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-1, -1, 6, 6))
    pcb = make_pcb(nets=nets, segments=segs, pads_by_net={}, board_info=bi, zones=zones)
    # the project's records and the board's own locks, as protection_map resolves them ('locked' wins)
    pcb._protection_map_memo = {'LANE': 'locked', 'RBUS': 'router bus', 'PBUS': 'bus', 'BBUS': 'bus',
                                'PAIR': 'diff-pair', 'LEN': 'length-matched', 'USR': 'user', 'SENS': 'sense:R1.1'}
    import protected_nets
    protected_nets.protect_planned(pcb, 'PLAN')
    return pcb


def rule_checks():
    try:
        from protected_nets import exchange_refusal
    except ImportError as e:
        check('1-9. the lift rule (protected_nets.exchange_refusal) exists', False, str(e))
        return
    pcb = rule_board()
    ids = {n.name: i for i, n in pcb.nets.items()}
    r = {n: exchange_refusal(pcb, ids[n]) for n in ids}
    check('1. a bus lane (locked copper) is refused', r['LANE'] == 'locked', r['LANE'])
    check("2. a router bus's member is refused", r['RBUS'] == 'router bus', r['RBUS'])
    check("3. a 'bus' net with a pour is lifted", r['PBUS'] is None, r['PBUS'])
    check("4. a 'bus' net with no pour is refused", r['BBUS'] == 'bus', r['BBUS'])
    check("5. a route the run's plan kept is lifted", r['PLAN'] is None, r['PLAN'])
    check('6. a net with no reason is lifted', r['FREE'] is None, r['FREE'])
    check('7. a routed diff pair is refused', r['PAIR'] == 'diff-pair', r['PAIR'])
    check('8. a length-matched net is refused', r['LEN'] == 'length-matched', r['LEN'])
    check("9. a user's reason is refused", r['USR'] == 'user', r['USR'])
    check('9b. the net of a held sensing line is lifted: the group holds the line alone', r['SENS'] is None, r['SENS'])


# ---- the rescue reads it --------------------------------------------------------------------------------------------
# The victim V's pad A stands at the closed end of a corridor two foreign walls make on both layers; its pad B is
# outside the corridor's closed end, 1 mm east. The walls are input copper. In front of the corridor's only door (its
# west end, flanked by short walls) runs a route of THIS run of net F on F.Cu, a U from F's north pad round the door
# to its south pad, both pads well west of the door; on B.Cu a wall of input copper closes the door. The rescue can
# join A and B only through the door on F.Cu, across F's route; F has a way of its own west of the door.
V, WALL, F = 1, 2, 3
DOOR_X = -1.0                 # the corridor's door, within the exchange's window of the gap A-B


def gap_board(f_reason):
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-9.0, -5.0, 3.0, 5.0))
    pads = {V: [make_pad(V, 0.0, 0.0, ref='U1', num='1', net_name='V', size_x=0.3, size_y=0.3),
                make_pad(V, 1.0, 0.0, ref='U2', num='1', net_name='V', size_x=0.3, size_y=0.3)],
            WALL: [],
            F: [make_pad(F, -3.5, 1.6, ref='U3', num='1', net_name='F', size_x=0.3, size_y=0.3),
                make_pad(F, -3.5, -1.6, ref='U4', num='1', net_name='F', size_x=0.3, size_y=0.3)]}
    walls = []
    for lay in ('F.Cu', 'B.Cu'):
        for y in (0.4, -0.4):
            walls.append(make_seg(DOOR_X, y, 0.5, y, layer=lay, net_id=WALL, width=0.2))
        walls.append(make_seg(0.5, -0.4, 0.5, 0.4, layer=lay, net_id=WALL, width=0.2))
        for y0, y1 in ((0.4, 1.3), (-0.4, -1.3)):
            walls.append(make_seg(DOOR_X, y0, DOOR_X, y1, layer=lay, net_id=WALL, width=0.2))
    fx = DOOR_X - 0.4
    f_route = [make_seg(-3.5, 1.6, fx, 1.6, layer='F.Cu', net_id=F, width=0.2),
               make_seg(fx, 1.6, fx, -1.6, layer='F.Cu', net_id=F, width=0.2),
               make_seg(fx, -1.6, -3.5, -1.6, layer='F.Cu', net_id=F, width=0.2)]
    walls.append(make_seg(fx, 1.3, fx, -1.3, layer='B.Cu', net_id=WALL, width=0.2))
    nets = {V: make_net(V, 'V'), WALL: make_net(WALL, 'W'), F: make_net(F, 'F')}
    zones = []
    if f_reason == 'bus':
        zones = [Zone(net_id=F, net_name='F', layer='B.Cu', clearance=0.2, min_thickness=0.2,
                      polygon=[(-8.5, 3.0), (-6.0, 3.0), (-6.0, 4.5), (-8.5, 4.5)])]
    pcb = make_pcb(nets=nets, segments=walls + f_route, pads_by_net=pads, board_info=bi, zones=zones)
    from rip_up_reroute import mark_input_copper
    pcb.segments[:] = walls
    mark_input_copper(pcb)
    pcb.segments.extend(f_route)
    pcb._protection_map_memo = {} if f_reason is None else {
        'F': f_reason, 'W': 'locked' if f_reason == 'locked' else 'user'}
    if f_reason == 'locked':
        for s in f_route:
            s.locked = True
    return pcb, f_route


def cfg():
    c = GridRouteConfig()
    c.layers = ['F.Cu', 'B.Cu']
    c.grid_step = 0.1
    c.clearance = 0.15
    c.track_width = 0.15
    c.via_size = 0.5
    c.via_drill = 0.3
    return c


def rescue(f_reason):
    import net_rescue
    pcb, f_route = gap_board(f_reason)
    f_result = {'net_name': 'F', 'net_id': F, 'new_segments': list(f_route), 'new_vias': []}
    state = SimpleNamespace(pcb_data=pcb, config=cfg(), routed_results={F: f_result}, results=[f_result],
                            remaining_net_ids=[V], routed_net_ids=[F], net_history={}, route_index=0)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        summary = net_rescue.rescue_failed_nets(state, [('V', V)])
        parts_v = net_rescue._net_component_info(pcb, V)[0]
        parts_f = net_rescue._net_component_info(pcb, F)[0]
    return summary, parts_v, parts_f, f_result, buf.getvalue()


def rescue_checks():
    s, pv, pf, fr, log = rescue('locked')
    check("10. a gap walled by a lane's route (locked) is not opened: the net left open, the lane untouched",
          bool(s) and s.get('unchanged') == ['V'] and pv == 2 and len(fr['new_segments']) == 3,
          f"summary {s and {k: s.get(k) for k in ('recovered', 'unchanged')}}, V {pv} part(s)")
    s, pv, pf, fr, log = rescue('router bus')
    check("11. a gap walled by a router bus member's route is not opened either",
          bool(s) and s.get('unchanged') == ['V'] and pv == 2 and len(fr['new_segments']) == 3,
          f"summary {s and {k: s.get(k) for k in ('recovered', 'unchanged')}}, V {pv} part(s)")
    s, pv, pf, fr, log = rescue('bus')
    moved = [ln.strip() for ln in log.splitlines() if 'by moving' in ln]
    check("12. a gap walled by a poured 'bus' net's route is opened: the net joined, F joined round it, its result "
          "holding its new copper",
          bool(s) and s.get('recovered') == ['V'] and pv == 1 and pf == 1 and bool(moved)
          and s.get('exchanges') == [{'net': 'V', 'moved': ['F']}],
          f"summary {s and {k: s.get(k) for k in ('recovered', 'unchanged', 'exchanges')}}, V {pv}, F {pf}; "
          f"{moved[:1]}")


def movable_checks():
    try:
        from pour_cut_exchange import movable_copper
    except ImportError as e:
        check('13. the cut-piece repair moves only lifted nets\' routes of this run', False, str(e))
        return
    from rip_up_reroute import mark_input_copper
    pcb = rule_board()
    ids = {n.name: i for i, n in pcb.nets.items()}
    handed = make_seg(0, 2, 1, 2, layer='F.Cu', net_id=ids['FREE'], width=0.15)
    pcb.segments.append(handed)
    mark_input_copper(pcb)
    run = {n: make_seg(0, 3 + k, 1, 3 + k, layer='B.Cu', net_id=ids[n], width=0.15)
           for k, n in enumerate(['LANE', 'RBUS', 'PBUS', 'PLAN', 'FREE', 'PAIR'])}
    locked = make_seg(0, 9, 1, 9, layer='B.Cu', net_id=ids['FREE'], width=0.15)
    locked.locked = True
    results = [{'net_id': ids[n], 'new_segments': [s], 'new_vias': []} for n, s in run.items()]
    results[-2]['new_segments'] += [handed, locked]
    mv = movable_copper(pcb, results)
    free = mv.get('FREE', (set(), set()))[0]
    check("13. the cut-piece repair moves only lifted nets' routes of this run: not a lane's, a router bus's or a "
          "pair's, never handed or locked copper",
          sorted(mv) == ['FREE', 'PBUS', 'PLAN'] and len(free) == 1
          and ('B.Cu', (0, 7), (1, 7)) in free, f"{ {n: len(s) for n, (s, v) in mv.items()} }")


def route_check():
    import json
    import re
    import shutil
    import subprocess
    import tempfile
    from run_utils import evidence, tool, tool_env
    tmp = tempfile.mkdtemp(prefix='exch_qfn_')
    try:
        base, qfn, out = (os.path.join(tmp, f'{t}.kicad_pcb') for t in ('base', 'qfn', 'out'))
        subprocess.run([sys.executable, '-B', tool('copy_board.py'),
                        os.path.join(ROOT, 'kicad_files', 'qfn_underpad_coupling.kicad_pcb'), base],
                       check=True, capture_output=True, env=tool_env())
        s = open(evidence(base, 'board copy'), encoding='utf-8').read()
        net_of = {}
        for k, top in enumerate(range(25, 33)):          # top pad p sits above 41 - p
            net_of[str(top)] = net_of[str(41 - top)] = f'N{k}'
        s = re.sub(r'(\(pad "(\d+)" smd roundrect\n(?:\t\t\t(?!\(uuid)[^\n]*\n)*)(\t\t\t\(uuid)',
                   lambda m: m.group(0) if m.group(2) not in net_of
                   else m.group(1) + f'\t\t\t(net "{net_of[m.group(2)]}")\n' + m.group(3), s)
        if s.count('(net "N') != 16:
            check('14. the QFN fixture', False, 'the pads were not given their nets')
            return
        open(qfn, 'w', encoding='utf-8').write(s)
        open(os.path.join(tmp, 'qfn.kicad_dru'), 'w').write(
            '(version 1)\n(rule "pin_clearance"\n  (constraint clearance (min 0.28mm)))\n')
        js = os.path.join(tmp, 'out.json')
        r = subprocess.run([sys.executable, '-B', '-X', 'utf8', tool('route.py'), qfn, out, '--nets', 'N*',
                            '--track-width', '0.1', '--clearance', '0.28', '--grid-step', '0.1',
                            '--via-size', '0.3', '--via-drill', '0.15', '--json-out', js],
                           capture_output=True, text=True, encoding='utf-8', errors='replace',
                           env=tool_env(), cwd=ROOT)
        log = r.stdout + r.stderr
        if r.returncode != 0 or not os.path.isfile(js):
            check('14. the QFN route ran', False, log[-800:])
            return
        summ = json.load(open(evidence(js), encoding='utf-8'))
        open_ = (set(summ.get('failed_single') or []) | set(summ.get('open_single') or [])
                 | {m['net_name'] for m in summ.get('failed_multipoint') or []})
        moved = [ln.strip() for ln in log.splitlines() if 'by moving' in ln]
        check("14. a route step's nets walled in by each other's routes are joined by moving them: the QFN's eight "
              "nets all routed at grid 0.1",
              not open_ and bool(moved), f"open {sorted(open_)}; {len(moved)} exchange(s) {moved[:1]}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    rule_checks()
    rescue_checks()
    movable_checks()
    route_check()
    print(f"{N[0] - len(BAD)}/{N[0]} checks passed")
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
