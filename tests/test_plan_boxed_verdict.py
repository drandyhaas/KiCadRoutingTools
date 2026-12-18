#!/usr/bin/env python3
"""The route step's plan asked for THE NETS WITH NO WAY ALONE (py_router/plan_together.py, plan_routes' `verdict`;
KICAD_PLAN_BOXED_ONLY with KICAD_PLAN_ONLY) gives the whole plan's `boxed`, each net's first leg searched once.

  python3 tests/test_plan_boxed_verdict.py

A net has no way where its first leg -- from its own copper to the nearest of its other pieces -- has none, and a
leg's cells are open or closed by the board and the keep-outs that bind its net alone: another net's route prices a
cell and closes none. So the verdict needs no route priced against another and none kept. The bus step's router round
asks it of two boards a round (route_bus.plan_boxed_start's `verdict`) and reads nothing else.

On two layers: net A free, net B's F.Cu pad walled in on F.Cu by a ring of net W's track with W's copper under it on
B.Cu (no via place: no way), net C and net D crossing one another (the whole plan prices one against the other):
1. the whole plan: B alone has no way;
2. the verdict: the same nets, and no route, no way recorded;
3. route.py with KICAD_PLAN_ONLY and KICAD_PLAN_BOXED_ONLY: the report's `boxed` the whole plan's, as route.py with
   KICAD_PLAN_ONLY alone writes it.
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
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path):
    """(0, 0)-(30, 40), F.Cu and B.Cu"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {'A': 1, 'B': 2, 'C': 3, 'D': 4, 'W': 5}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]

    def pad(ref, x, y, net, layer, size=0.4):
        mask = 'F.Mask' if layer == 'F.Cu' else 'B.Mask'
        return [f'\t(footprint "synth:P" (layer "{layer}") (uuid "{U()}") (at {x} {y})',
                f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
                f'\t\t(pad "1" smd rect (at 0 0) (size {size} {size}) (layers "{layer}" "{mask}") (net {nets[net]} "{net}") (uuid "{U()}"))',
                '\t)']

    def seg(x1, y1, x2, y2, net, w=0.15, layer='F.Cu'):
        return f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "{layer}") (net {nets[net]}) (uuid "{U()}"))'
    L += pad('A1', 5, 5, 'A', 'F.Cu') + pad('A2', 25, 5, 'A', 'F.Cu')
    # B1 inside a ring of W on F.Cu, W's 2.4 mm pad under it on B.Cu: no via place, no way
    L += pad('B1', 10, 20, 'B', 'F.Cu') + pad('B2', 25, 20, 'B', 'B.Cu')
    L += [seg(9.2, 19.2, 10.8, 19.2, 'W'), seg(10.8, 19.2, 10.8, 20.8, 'W'), seg(10.8, 20.8, 9.2, 20.8, 'W'),
          seg(9.2, 20.8, 9.2, 19.2, 'W')]
    L += pad('WB', 10, 20, 'W', 'B.Cu', 2.4) + pad('W2', 3, 37, 'W', 'F.Cu')
    # C and D cross: the whole plan prices one route against the other
    L += pad('C1', 5, 30, 'C', 'F.Cu') + pad('C2', 25, 34, 'C', 'F.Cu')
    L += pad('D1', 5, 34, 'D', 'F.Cu') + pad('D2', 25, 30, 'D', 'F.Cu')
    for (x1, y1), (x2, y2) in (((0, 0), (30, 0)), ((30, 0), (30, 40)), ((30, 40), (0, 40)), ((0, 40), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import plan_together as pt
    b = os.path.join(td, 'verdict.kicad_pcb')
    board(b)
    pcb = quiet(parse_kicad_pcb, b)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.1, track_width=0.15, via_size=0.45, via_drill=0.3,
                          grid_step=0.05)
    nets = [ids[n] for n in ('A', 'B', 'C', 'D')]
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    routes, rep = pt.plan_routes(pcb, cfg, nets, base, rounds=1)
    check('1. the whole plan: B alone has no way', sorted(rep['boxed']) == ['B'] and len(routes) == 3,
          f'boxed {rep["boxed"]}, {len(routes)} route(s)')
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    dbg = {}
    routes_v, rep_v = pt.plan_routes(pcb, cfg, nets, base, rounds=1, dbg=dbg, verdict=True)
    check('2. the verdict: the same nets with no way, no route kept, no way recorded',
          sorted(rep_v['boxed']) == sorted(rep['boxed']) and not routes_v and not pt._ways_found(dbg),
          f'boxed {rep_v["boxed"]}, {len(routes_v)} route(s)')
    got = {}
    for tag, extra in (('whole', {}), ('verdict', {'KICAD_PLAN_BOXED_ONLY': '1'})):
        rep_p = os.path.join(td, f'{tag}.json')
        env = dict(os.environ, KICAD_PLAN_TOGETHER='1', KICAD_PLAN_ROUNDS='1', KICAD_PLAN_ONLY=rep_p, **extra)
        env.pop('KICAD_PLAN_BOXED_ONLY', None) if not extra else None
        subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), b, '--output',
                        os.path.join(td, f'{tag}.kicad_pcb'), '--nets', '*', '--layers', 'F.Cu', 'B.Cu',
                        '--grid-step', '0.05', '--clearance', '0.1', '--track-width', '0.15', '--via-size', '0.45',
                        '--via-drill', '0.3'], env=env, capture_output=True, text=True)
        try:
            with open(rep_p, encoding='utf-8') as f:
                got[tag] = json.load(f)
        except (OSError, ValueError):
            got[tag] = None
    w, v = got['whole'], got['verdict']
    check('3. route.py with KICAD_PLAN_BOXED_ONLY: the report\'s boxed the whole plan\'s, and no way recorded',
          w is not None and v is not None and sorted(w['boxed']) == sorted(v['boxed']) == ['B']
          and w.get('ways') and not v.get('ways'),
          f'whole {w and sorted(w["boxed"])}, verdict {v and sorted(v["boxed"])}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
