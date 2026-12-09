#!/usr/bin/env python3
"""A net whose way the route step's plan found and did not keep as drawn is handed to the pass that asks the nets
with no route of their own first, at the fine grid (py_router/plan_together.py: plan_run's `_plan_boxed`;
net_rescue.route_boxed_first).

  python3 tests/test_plan_dropped_asked_first.py

The plan reads a via at its exact reach; the run's search reads it a quarter cell wider. A net whose one way out of
a pocket of vias is an exact fit has a way in the plan and none in the search. Where the plan then dropped that route
as drawn -- one of its new vias a micrometre inside the reach of another kept route's diagonal run -- the net was
left to the search alone: searched late, on the router's own map, it found no way at any size and shipped open. The
pass that asks first (route_boxed_first) leaves to the search every net the search has a way for, so it is handed
every net the plan leaves with no route of its own.

1. a net with no way, one on ground a kept route takes: handed on, as before;
2. a net whose route the plan dropped as too close as drawn: handed on;
3. ...and one whose route it dropped as inside a keep-out as drawn;
4. a net whose route is kept: not handed on.
"""
import contextlib
import io
import os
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


NAMES = ['K', 'B', 'S', 'C', 'O']        # kept, no way, on shared ground, too close as drawn, in a keep-out as drawn


def board(path):
    """(0, 0)-(30, 30), F.Cu and B.Cu: five nets of two pads each, 4 mm apart, rows 4 mm from one another"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {n: i + 1 for i, n in enumerate(NAMES)}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]
    for k, n in enumerate(NAMES):
        for j, x in enumerate((10, 14)):
            L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {5 + 4 * k})',
                  f'\t\t(property "Reference" "{n}{j}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
                  f'\t\t(pad "1" smd circle (at 0 0) (size 0.35 0.35) (layers "F.Cu" "F.Mask") (net {nets[n]} "{n}") (uuid "{U()}"))',
                  '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (30, 0)), ((30, 0), (30, 30)), ((30, 30), (0, 30)), ((0, 30), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    import env_knobs
    import plan_together as pt
    b = os.path.join(td, 'five.kicad_pcb')
    board(b)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(b)
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.1, track_width=0.15, via_size=0.45, via_drill=0.3,
                          grid_step=0.05)
    real = pt.plan_routes

    def judged(pcb_, config, net_ids, base, *a, **k):
        """the plan as it is, its verdict on four of the five nets rewritten: the routes it kept for them taken out
        of what it hands on, each named in the list of its report that the case is about"""
        routes, rep = real(pcb_, config, net_ids, base, *a, **k)
        for n, where in (('B', 'boxed'), ('S', 'shared'), ('C', 'close'), ('O', 'keepout')):
            if routes.pop(ids[n], None) is not None:
                rep['planned'] -= 1
            rep[where] = list(rep.get(where) or ()) + [n]
        return routes, rep
    saved = (pt.plan_routes, env_knobs.PLAN_TOGETHER, env_knobs.PLAN_ONLY)
    pt.plan_routes, env_knobs.PLAN_TOGETHER, env_knobs.PLAN_ONLY = judged, True, None
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in NAMES])
    finally:
        pt.plan_routes, env_knobs.PLAN_TOGETHER, env_knobs.PLAN_ONLY = saved
    first = set(getattr(cfg, '_plan_boxed', None) or ())
    name = {i: n for n, i in ids.items()}
    got = sorted(name[i] for i in first)
    check('1. a net with no way and one on ground a kept route takes are handed to the pass that asks first',
          {'B', 'S'} <= set(got), f'handed on: {got}')
    check('2. a net whose route the plan found and dropped as too close as drawn is handed on too', 'C' in got,
          f'handed on: {got}' + ('' if 'C' in got else ' -- left to the search alone, which may have no way where the plan had one'))
    check('3. ...and one whose route it dropped as inside a keep-out as drawn', 'O' in got, f'handed on: {got}')
    check('4. a net whose route is kept is not', 'K' not in got and ids['K'] in (getattr(cfg, '_planned_routes', None) or {}),
          f'handed on: {got}; routes kept: {sorted(name[i] for i in (getattr(cfg, "_planned_routes", None) or {}))}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
