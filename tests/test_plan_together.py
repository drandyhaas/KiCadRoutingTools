#!/usr/bin/env python3
"""A run's nets planned together (py_router/plan_together.py).

  python3 tests/test_plan_together.py

The board: two walls of foreign pads cross it, with ONE corridor between them, on the one layer routed -- wide enough
for two tracks side by side at the track pitch and no wider. Two nets, each with a pad above the walls and one below,
must both pass it. A route down the corridor's middle leaves neither side room for a second; two routes pass only
with each to one side. A third net, of three pads, lies clear of the walls.

1. a net planned ALONE runs down the corridor's middle (the change detector for 2: the middle IS where one route
   goes, so two routes a pitch apart have each given way);
2. the two nets planned together both pass the corridor, a pitch apart;
3. the three-pad net's route reaches every pad: two legs, the second from the first;
4. the crate's search (grid_router.plan_search) and the module's own return the same routes;
5. route.py routes the three nets by the plan, every net joined, and check_drc finds nothing; no search map is made ready for any of them, and the
   run's map holds their routes when it ends;
6. ...with KICAD_PLAN_TOGETHER=0 there is no plan, and a run cancelled while its nets are planned stops there, with none;
   The plan says how far it is: the run's progress_callback is told of its rounds, one rising fraction;
7. the hooks of a step that runs the plan for its own ends: KICAD_PLAN_ONLY=<file> has the plan's report written
   there and the run ended before it routes anything; KICAD_PLAN_ROUNDS and KICAD_PLAN_MAX_PADS are the plan's rounds
   and the most pads a planned net may have.

A second board, two layers: an SMD pad fenced on its own layer by a ring of foreign pads, its net's other pad on the
far layer -- the one way out a via in the pad itself, which the router's search takes.

8. the plan finds that way: the net planned, its via inside its own pad (read "no way", it was left to the search
   after every planned route had taken its ground);
9. route.py routes it by the plan, joined, and check_drc finds nothing;
10. ...and the same pad UNFENCED, its own layer priced above the far one so that a via in the pad is the cheapest way
   down: the plan's via stands beside the pad, not in it -- a via in a pad is one the fab must fill and cap, taken
   only where the pad has no other way out.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import env_knobs                                                         # noqa: E402
import obstacle_cache                                                    # noqa: E402
from run_utils import tool                                               # noqa: E402

BAD = []
N = [0]
TRACK = CLEAR = 0.15
STEP = 0.1
MID = 10.0                                                               # the corridor's middle (x, mm)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, pads, w=20, h=50):
    """a board: `pads` [(ref, x, y, net name)] (through-hole, 0.8 mm) and the outline (0, 0)-(w, h)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net in pads:
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" thru_hole circle (at 0 0) (size 0.8 0.8) (drill 0.4) (layers "*.Cu" "*.Mask") (net {nid[net]} "{net}") (uuid "{U()}"))',
              '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (w, 0)), ((w, 0), (w, h)), ((w, h), (0, h)), ((0, h), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def pads():
    """the corridor (its walls 1.0 mm apart, copper to copper: track centres fit from 0.275 mm left of the middle to
    0.275 right -- two a pitch apart, none beside one in the middle), the walls across the board, the three nets"""
    out, k = [], 0
    ys = [round(20.0 + 0.9 * i, 2) for i in range(12)]
    for y in ys:                                                         # the corridor's two sides
        for x in (MID - 0.9, MID + 0.9):
            out.append((f'W{k}', round(x, 2), y, 'WALL'))
            k += 1
    row = ys[5]
    xs = [round(MID - 0.9 - 0.9 * i, 2) for i in range(1, 10)] + [0.5] \
        + [round(MID + 0.9 + 0.9 * i, 2) for i in range(1, 10)] + [19.5]
    for x in xs:                                                         # ...and the walls out to the board's edges
        out.append((f'W{k}', x, row, 'WALL'))
        k += 1
    out += [('A1', MID, 10, 'A'), ('A2', MID, 40, 'A'), ('B1', 6, 10, 'B'), ('B2', 6, 40, 'B'),
            ('C1', 4, 4, 'C'), ('C2', 16, 4, 'C'), ('C3', 10, 7, 'C')]
    return out


def fenced(path, ring=True):
    """the second board (two layers, 20 x 30 mm): D1, a 1 mm SMD pad on F.Cu at (10, 10), ringed on F.Cu by eight
    0.8 mm pads of another net 0.15 mm off it and 0.25 mm off one another (no track passes) -- with `ring`; D2 on
    B.Cu at (10, 20); and a net E clear of it all (a plan is made of two nets or more)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "D")', '\t(net 2 "WALL")', '\t(net 3 "E")']

    def smd(ref, x, y, side, size, net, name):
        L.extend([f'\t(footprint "synth:S" (layer "{side}.Cu") (uuid "{U()}") (at {x} {y})',
                  f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
                  f'\t\t(pad "1" smd rect (at 0 0) (size {size} {size}) (layers "{side}.Cu" "{side}.Mask") (net {net} "{name}") (uuid "{U()}"))',
                  '\t)'])
    smd('D1', 10, 10, 'F', 1.0, 1, 'D')
    smd('D2', 10, 20, 'B', 1.0, 1, 'D')
    smd('E1', 4, 4, 'F', 1.0, 3, 'E')
    smd('E2', 16, 4, 'F', 1.0, 3, 'E')
    k = 0
    for dx in (-1.05, 0, 1.05) if ring else ():
        for dy in (-1.05, 0, 1.05):
            if dx or dy:
                smd(f'W{k}', round(10 + dx, 2), round(10 + dy, 2), 'F', 0.8, 2, 'WALL')
                k += 1
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 30)), ((20, 30), (0, 30)), ((0, 30), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def in_corridor(legs):
    """the x (mm) of a route's cells halfway down the corridor"""
    return sorted({round(gx * STEP, 3) for way, *_e in legs for gx, gy, _li in way if abs(gy * STEP - 25.0) < 1e-6})


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import plan_together as pt
    b_in = os.path.join(td, 'in.kicad_pcb')
    board(b_in, pads())
    pcb = quiet(parse_kicad_pcb, b_in)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3,
                          grid_step=STEP)

    def plan(names, **kw):
        nets = [ids[n] for n in names]
        return pt.plan_routes(pcb, cfg, nets, quiet(build_base_obstacle_map, pcb, cfg, nets), **kw)

    alone, _r = plan(['A'])
    xa = in_corridor(alone.get(ids['A'], []))
    check('1. a net planned alone runs down the corridor\'s middle', xa == [MID], f'at x = {xa}')
    both, rep = plan(['A', 'B', 'C'])
    xs = in_corridor(both.get(ids['A'], []))
    xa, xb = in_corridor(both.get(ids['A'], [])), in_corridor(both.get(ids['B'], []))
    check('2. the two nets planned together both pass the corridor, a pitch apart',
          len(xa) == 1 and len(xb) == 1 and abs(xa[0] - xb[0]) >= TRACK + CLEAR - 1e-6,
          f'at x = {xa} and {xb}, {rep["rounds"]} round(s)')
    legs = both.get(ids['C'], [])
    ends = {(round(way[-1][0] * STEP, 2), round(way[-1][1] * STEP, 2)) for way, *_e in legs}
    c_pads = {(p.global_x, p.global_y) for p in pcb.nets[ids['C']].pads}
    check('3. the three-pad net\'s route reaches every pad, in two legs',
          len(legs) == 2 and len(ends) == 2 and ends <= c_pads, f'{len(legs)} leg(s), ending at {sorted(ends)}')
    import grid_router
    own, _r = plan(['A', 'B', 'C'], search='py')
    told = []
    plan(['A', 'B', 'C'], progress=lambda i, n, label='': told.append((i / n if n else None, label)))
    part = [f for f, _l in told if f is not None]
    check('4. the plan says how far it is, a fraction that never falls', bool(part) and part == sorted(part) and part[-1] <= 1.0
          and 'Planning the nets together, round 1' in told[0][1], f'{told[:2]} .. {told[-1:]}')
    check('4. the crate\'s search and the module\'s own return the same routes',
          hasattr(grid_router, 'plan_search') and own == both and len(both) == 3,
          'the crate has no plan_search' if not hasattr(grid_router, 'plan_search') else f'{len(both)} net(s)')

    def route(tag, env):
        out = os.path.join(td, f'{tag}.kicad_pcb')
        e = {k: v for k, v in os.environ.items() if k != 'KICAD_PLAN_TOGETHER'}
        e.update(env)
        r = subprocess.run([sys.executable, tool('route.py'), b_in, out, '--nets', 'A', 'B', 'C', '--layers', 'F.Cu',
                            '--clearance', str(CLEAR), '--track-width', str(TRACK), '--via-size', '0.5',
                            '--via-drill', '0.3', '--grid-step', str(STEP)], env=e, capture_output=True, text=True)
        return out, r.stdout + r.stderr

    out, log = route('planned', {})
    made = os.path.isfile(out)
    joined, drc = [], '(no board)'
    if made:
        import check_connected as cc
        p = quiet(parse_kicad_pcb, out)
        for name in 'ABC':
            i = {n.name: k for k, n in p.nets.items()}[name]
            r = quiet(cc.check_net_connectivity, i, [s for s in p.segments if s.net_id == i],
                      [v for v in p.vias if v.net_id == i], p.nets[i].pads, [], pcb_data=p)
            joined.append(bool(r.get('connected')))
        d = subprocess.run([sys.executable, tool('check_drc.py'), out, '--clearance', str(CLEAR)],
                           capture_output=True, text=True)
        drc = 'clean' if d.returncode == 0 else (d.stdout + d.stderr)[-400:]
    check('5. route.py routes the three nets by the plan, every net joined, check_drc clean',
          made and 'Plan: 3 of 3 net(s)' in log and log.count('Routed by the plan') == 3 and joined == [True] * 3
          and drc == 'clean',
          f'{log.count("Routed by the plan")} by the plan, joined {joined}, check_drc {drc}'
          if made else log[-600:])
    import route as R
    import single_ended_loop as loop
    ready, real, ends = [], loop.prepare_obstacles_inplace, []
    held, audit = env_knobs.OBSTACLE_AUDIT, obstacle_cache.run_obstacle_audit
    loop.prepare_obstacles_inplace = lambda *a, **k: ready.append(a[3]) or real(*a, **k)
    env_knobs.OBSTACLE_AUDIT, obstacle_cache.run_obstacle_audit = True, lambda *a, **k: ends.append(a) or audit(*a, **k)
    told = io.StringIO()
    try:
        with contextlib.redirect_stdout(told):
            R.batch_route(b_in, os.path.join(td, 'own.kicad_pcb'), ['A', 'B', 'C'], layers=['F.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3, grid_step=STEP)
    finally:
        loop.prepare_obstacles_inplace = real
        env_knobs.OBSTACLE_AUDIT, obstacle_cache.run_obstacle_audit = held, audit
    mine = ends[0][2][ids['A']] if ends else None
    check('5. ...with no map made ready for a search, and theirs on the run\'s map in the end', ready == [] and told.getvalue().count('Routed by the plan') == 3
          and 'BALANCED' in told.getvalue() and 'LEAK' not in told.getvalue() and mine is not None and ends[0][1].is_blocked(round(xs[0] / STEP), 250, 0),
          f'made ready for {ready}, {[l.strip() for l in told.getvalue().splitlines() if "BALANCED" in l or "LEAK" in l]}')
    _out, log = route('plain', {'KICAD_PLAN_TOGETHER': '0'})
    check('6. switched off there is no plan', 'Plan:' not in log and 'Routed by the plan' not in log)
    from routing_exceptions import RoutingCancelled
    asked, ended = [], False
    try:
        quiet(pt.plan_run, pcb, cfg, [(n, ids[n]) for n in 'ABC'], cancel_check=lambda: asked.append(1) or len(asked) > 2)
    except RoutingCancelled:
        ended = True
    check('6. ...and a run cancelled while its nets are planned ends there, at the next search, with none',
          ended and len(asked) == 3 and not getattr(cfg, '_planned_routes', None), f'asked {len(asked)} time(s)')
    rep = os.path.join(td, 'plan.json')
    out, log = route('only', {'KICAD_PLAN_ONLY': rep, 'KICAD_PLAN_ROUNDS': '1', 'KICAD_PLAN_MAX_PADS': '2'})
    try:
        with open(rep, encoding='utf-8') as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    check('7. the plan alone: its report written, one round of it, the three-pad net left out, nothing routed',
          d.get('nets') == 2 and d.get('rounds') == 1 and d.get('boxed') == [] and not os.path.isfile(out)
          and 'Routed by the plan' not in log, f'report {d}, a board written: {os.path.isfile(out)}')

    # ---- a pad whose one way out is a via in the pad itself
    f_in = os.path.join(td, 'fenced.kicad_pcb')
    fenced(f_in)
    fp = quiet(parse_kicad_pcb, f_in)
    d_id = {n.name: i for i, n in fp.nets.items()}['D']
    cfg2 = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3,
                           grid_step=STEP)
    got, rep2 = pt.plan_routes(fp, cfg2, [d_id], quiet(build_base_obstacle_map, fp, cfg2, [d_id]))
    hops = [(gx * STEP, gy * STEP) for way, *_e in got.get(d_id, []) for (gx, gy, la), (_x, _y, lb) in zip(way, way[1:])
            if la != lb]
    check('8. a pad fenced on its own layer: the plan finds its way, a via inside its own pad',
          d_id in got and not rep2['boxed'] and hops and all(abs(x - 10) <= 0.5 and abs(y - 10) <= 0.5 for x, y in hops),
          f'boxed {rep2["boxed"]}, layer changes at {hops}')
    f_out = os.path.join(td, 'fenced_out.kicad_pcb')
    e = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
    e['KICAD_PLAN_TOGETHER'] = '1'
    r = subprocess.run([sys.executable, tool('route.py'), f_in, f_out, '--nets', 'D', 'E', '--layers', 'F.Cu', 'B.Cu',
                        '--clearance', str(CLEAR), '--track-width', str(TRACK), '--via-size', '0.5',
                        '--via-drill', '0.3', '--grid-step', str(STEP)], env=e, capture_output=True, text=True)
    log = r.stdout + r.stderr
    joined, drc = False, '(no board)'
    if os.path.isfile(f_out):
        import check_connected as cc
        p = quiet(parse_kicad_pcb, f_out)
        i = {n.name: k for k, n in p.nets.items()}['D']
        joined = bool(quiet(cc.check_net_connectivity, i, [s for s in p.segments if s.net_id == i],
                            [v for v in p.vias if v.net_id == i], p.nets[i].pads, [], pcb_data=p).get('connected'))
        d = subprocess.run([sys.executable, tool('check_drc.py'), f_out, '--clearance', str(CLEAR)],
                           capture_output=True, text=True)
        drc = 'clean' if d.returncode == 0 else (d.stdout + d.stderr)[-400:]
    check('9. ...and route.py routes it by the plan, joined, check_drc clean',
          'Plan: 2 of 2 net(s)' in log and log.count('Routed by the plan') == 2 and joined and drc == 'clean',
          f'{log.count("Routed by the plan")} by the plan, D joined {joined}, check_drc {drc}'
          if os.path.isfile(f_out) else log[-600:])
    o_in = os.path.join(td, 'open.kicad_pcb')
    fenced(o_in, ring=False)
    op = quiet(parse_kicad_pcb, o_in)
    d_id = {n.name: i for i, n in op.nets.items()}['D']
    cfg3 = GridRouteConfig(layers=['F.Cu', 'B.Cu'], layer_costs=[3.0, 1.0], clearance=CLEAR, track_width=TRACK,
                           via_size=0.5, via_drill=0.3, grid_step=STEP)
    got, rep3 = pt.plan_routes(op, cfg3, [d_id], quiet(build_base_obstacle_map, op, cfg3, [d_id]))
    hops = [(gx * STEP, gy * STEP) for way, *_e in got.get(d_id, []) for (gx, gy, la), (_x, _y, lb) in zip(way, way[1:])
            if la != lb]
    check('10. ...the same pad unfenced, a via in it the cheapest way down: the plan\'s via stands beside the pad',
          d_id in got and hops and all(abs(x - 10) > 0.5 or abs(y - 10) > 0.5 for x, y in hops),
          f'planned {d_id in got}, layer changes at {hops}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
