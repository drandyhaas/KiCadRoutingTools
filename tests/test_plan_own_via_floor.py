#!/usr/bin/env python3
"""A planned route's own vias keep the drill hole-to-hole floor (py_router/plan_together.py, KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_own_via_floor.py

Two vias of one net may touch; their drills may not. The plan finds a net's route one leg after another, and a leg
saw nothing of the vias the legs before it laid: a leg to a pad on a layer the first leg had already reached through
a via laid a via of its own beside that one, its drill inside the floor. Measured: a three-pad net shipped two vias
0.30 mm apart under a 0.25 mm floor (check_drc and KiCad: VIA-DRILL-HOLE), past the sub-grid via nudge (the pair was
two grid cells short) and past the fold onto one via (a pour on both outer layers refused every bridge).

The board: net S has P1 on F.Cu far off, and P2 on B.Cu and P3 on F.Cu side by side inside a ring of another net's
tracks drawn on both outer layers, so that its route reaches them on the inner layer and needs a via to each outer
layer. Net T lies clear of it (a plan is made of two nets or more). The board's drill hole-to-hole floor is 0.35 mm,
so a pair the old plan laid there is two grid cells short of it, as in the field.

1. the plan, by the crate's search and by the module's own: S's route reaches every pad, its vias keep the floor
   from one another, and its second leg rides the via of its first (two vias, not three);
2. the crate's search and the module's own return the same routes;
3. a route whose ONE leg lays two vias closer than the floor (a search made to return such a leg) is not kept: it is
   named among the routes too close as drawn, and left to the router's search;
4. route.py with the knob, a pour of a third net over the ring on F.Cu and B.Cu: S routed by the plan with two vias,
   every pad joined, no warning of a close via pair, and check_drc finds nothing (no VIA-DRILL-HOLE).
"""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool                                               # noqa: E402

BAD = []
N_ = [0]
TRACK, CLEAR, VIA, DRILL, H2H, STEP = 0.1, 0.1, 0.25, 0.15, 0.35, 0.05
FLOOR = DRILL + H2H                                                      # two of the plan's vias, centre to centre
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
PADS = [('P1', 3, 9.5, 'F.Cu', 'S', 0.5, 0.5), ('P2', 11.65, 8.642, 'B.Cu', 'S', 0.4, 0.46),
        ('P3', 12.239, 9.285, 'F.Cu', 'S', 0.775, 0.5), ('P4', 1.5, 19, 'F.Cu', 'T', 0.5, 0.5),
        ('P5', 4, 19, 'F.Cu', 'T', 0.5, 0.5), ('P6', 18, 2, 'F.Cu', 'G', 0.5, 0.5)]
RING = [(10, 7, 14, 7), (14, 7, 14, 11), (14, 11, 10, 11), (10, 11, 10, 7)]


def check(what, ok, detail=''):
    N_[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, pour):
    """the board (the module's text); `pour`: net G poured over the ring on F.Cu and B.Cu"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(['G', 'S', 'T', 'W'])}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, layer, net, sx, sy in PADS:
        mask = 'F.Mask' if layer == 'F.Cu' else 'B.Mask'
        L += [f'\t(footprint "synth:P" (layer "{layer}") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{layer}" "{mask}") (net {nid[net]} "{net}") '
              f'(uuid "{U()}"))', '\t)']
    for layer in ('F.Cu', 'B.Cu'):
        for x1, y1, x2, y2 in RING:
            L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.1) (layer "{layer}") (net {nid["W"]}) '
                     f'(uuid "{U()}"))')
        if pour:
            L += [f'\t(zone (net {nid["G"]}) (net_name "G") (layer "{layer}") (uuid "{U()}") (hatch edge 0.5)',
                  '\t\t(connect_pads (clearance 0.1)) (min_thickness 0.1) (filled_areas_thickness no)',
                  '\t\t(fill (thermal_gap 0.3) (thermal_bridge_width 0.3))',
                  '\t\t(polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5))))']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def closest(pts):
    return min((math.dist(a, b) for i, a in enumerate(pts) for b in pts[i + 1:]), default=None)


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import grid_router
    import plan_together as pt
    b_in = os.path.join(td, 'in.kicad_pcb')
    board(b_in, pour=False)
    pcb = quiet(parse_kicad_pcb, b_in)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=LAYERS, clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL,
                          grid_step=STEP, hole_to_hole_clearance=H2H)
    nets = [ids['S'], ids['T']]
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    s_pads = {(round(p.global_x, 3), round(p.global_y, 3)) for p in pcb.nets[ids['S']].pads}

    def plan(**kw):
        routes, rep = pt.plan_routes(pcb, cfg, nets, base, **kw)
        return routes, rep, pt.route_results(cfg, routes)

    got = {}
    for how in ('crate', 'py'):
        routes, rep, res = plan(search=None if how == 'crate' else 'py')
        got[how] = routes
        legs = routes.get(ids['S'], [])
        vias = [(v.x, v.y) for v in (res.get(ids['S']) or {}).get('new_vias', [])]
        ends = [(way[k][0] * STEP, way[k][1] * STEP) for way, *_e in legs for k in (0, -1)]
        reached = all(any(math.dist(e_, q) <= STEP for e_ in ends) for q in s_pads)
        d = closest(vias)
        check(f'1. ({how}) the route reaches every pad, its vias the floor apart, the second leg on the first\'s via',
              len(legs) == 2 and reached and len(vias) == 2 and d is not None and d >= FLOOR - 1e-6,
              f'{len(legs)} leg(s), vias {vias}, closest {d if d is None else round(d, 3)} mm (floor {FLOOR} mm)')
    check('2. the crate\'s search and the module\'s own return the same routes',
          hasattr(grid_router, 'plan_search') and got['crate'] == got['py'] and len(got['crate']) == 2,
          f'{len(got["crate"])} net(s)')

    # 3. a search made to lay two vias one cell apart in ONE leg of S: (i, a) -> (i, b) becomes
    #    (i, a) -> (i, m) -> (i + 1, m) -> (i + 1, b) -> (i, b)
    real = grid_router.plan_search

    def doubled(*a, **k_):
        path = real(*a, **k_)
        n, nid = len(a[6]), a[9]
        if not path or nid != ids['S']:
            return path
        for k in range(1, len(path)):
            u, p = path[k], path[k - 1]
            if p % n == u % n and p != u:
                i, la, lb = u % n, p // n, u // n
                m = next(li for li in range(len(LAYERS)) if li not in (la, lb))
                return path[:k] + [m * n + i, m * n + i + 1, lb * n + i + 1] + path[k:]
        return path
    grid_router.plan_search = doubled
    try:
        routes, rep, _res = plan()
    finally:
        grid_router.plan_search = real
    check('3. a route whose one leg lays two vias closer than the floor is not kept: too close as drawn',
          ids['S'] not in routes and 'S' in rep['close'] and ids['T'] in routes,
          f"kept {sorted(pcb.nets[k].name for k in routes)}, too close as drawn {rep['close']}")

    # 4. the run, the pour over the ring on both outer layers
    b_in = os.path.join(td, 'poured.kicad_pcb')
    board(b_in, pour=True)
    out = os.path.join(td, 'out.kicad_pcb')
    e = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
    e['KICAD_PLAN_TOGETHER'] = '1'
    r = subprocess.run([sys.executable, tool('route.py'), b_in, out, '--nets', 'S', 'T', '--layers', *LAYERS,
                        '--layer-costs', '1', '1', '1', '--clearance', str(CLEAR), '--track-width', str(TRACK),
                        '--via-size', str(VIA), '--via-drill', str(DRILL), '--grid-step', str(STEP),
                        '--hole-to-hole-clearance', str(H2H)], env=e, capture_output=True, text=True)
    log = r.stdout + r.stderr
    made = os.path.isfile(out)
    joined, vias, types = None, [], '(no board)'
    if made:
        import check_connected as cc
        p = quiet(parse_kicad_pcb, out)
        i = {n.name: k for k, n in p.nets.items()}['S']
        joined = bool(quiet(cc.check_net_connectivity, i, [s for s in p.segments if s.net_id == i],
                            [v for v in p.vias if v.net_id == i], p.nets[i].pads, [], pcb_data=p).get('connected'))
        vias = [(v.x, v.y) for v in p.vias if v.net_id == i]
        jd = os.path.join(td, 'drc.json')
        subprocess.run([sys.executable, tool('check_drc.py'), out, '--clearance', str(CLEAR),
                        '--hole-to-hole-clearance', str(H2H), '--json', jd], capture_output=True, text=True)
        try:
            with open(jd) as f:
                d = json.load(f)
            types = {k: v for k, v in (d.get('by_type') or {}).items() if v} if int(d['violations']) else {}
        except (OSError, ValueError, KeyError, TypeError) as ex:
            types = f'(check_drc gave no report: {ex})'
    by_plan = sum(1 for k, line in enumerate(log.splitlines()) if 'Routed by the plan' in line)
    check('4. route.py with the knob, a pour on both outer layers: S by the plan with two vias, joined, check_drc '
          'clean',
          made and by_plan == 2 and joined is True and len(vias) == 2 and types == {}
          and 'same-net via pair(s) closer than' not in log,
          f'{by_plan} net(s) by the plan, S joined {joined}, vias {vias}, check_drc {types}'
          if made else log[-600:])

print(f'{N_[0] - len(BAD)}/{N_[0]} checks passed')
sys.exit(1 if BAD else 0)
