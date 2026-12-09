#!/usr/bin/env python3
"""The route step's plan joins a pad to its net's copper wherever that copper stands ON the pad, not at its centre alone
(py_router/plan_together.py, the nets' pieces: connectivity.endpoint_reaches_pad, the predicate the graders read).

  python3 tests/test_plan_pad_copper_off_centre.py

A fanout's stub that left a ball a few micrometres off its centre, and a via in a ball's pad as far off it, were read as
no copper of the ball's: its piece the pad alone, walled in by the array round it on its layer, and the net "no way"
every round -- left to the router's search, unplanned. KiCad joins them, as every grader does.

On two layers, each pad walled in on F.Cu by a ring of another net's track, its net's other pad on B.Cu:
1. a pad whose stub begins 2 um off its centre, a via at the stub's end inside the ring: planned, by way of the via;
2. a pad with a via in it 3 um off its centre: planned;
3. a pad whose stub stops short of it (its cap clear of the pad's copper): not joined -- its way is not the stub's
   via but its own, a via in the pad (open to its net once it has no other way).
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


def board(path):
    """(0, 0)-(30, 40), F.Cu and B.Cu. Nets A, C, E each: a pad on F.Cu at x 10 inside a ring of net W's track on F.Cu,
    and a pad on B.Cu at x 20. A: stub (10.002, 10.001)-(10.6, 10) on F.Cu, via 0.45/0.3 at (10.6, 10). C: a 0.6 pad,
    via 0.3/0.15 at (10.003, 20.002). E: stub (10.4, 30)-(10.6, 30), via at (10.6, 30) -- the stub's cap 0.17 mm short
    of the pad"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {'A': 1, 'C': 2, 'E': 3, 'W': 4}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]

    def pad(ref, x, y, net, layer, shape='circle', size=0.35):
        mask = 'F.Mask' if layer == 'F.Cu' else 'B.Mask'
        return [f'\t(footprint "synth:P" (layer "{layer}") (uuid "{U()}") (at {x} {y})',
                f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
                f'\t\t(pad "1" smd {shape} (at 0 0) (size {size} {size}) (layers "{layer}" "{mask}") (net {nets[net]} "{net}") (uuid "{U()}"))',
                '\t)']

    def seg(x1, y1, x2, y2, net, w=0.12, layer='F.Cu'):
        return f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "{layer}") (net {nets[net]}) (uuid "{U()}"))'

    def via(x, y, net, size=0.45, drill=0.3):
        return f'\t(via (at {x} {y}) (size {size}) (drill {drill}) (layers "F.Cu" "B.Cu") (net {nets[net]}) (uuid "{U()}"))'

    def ring(x0, y0, x1, y1):
        return [seg(x0, y0, x1, y0, 'W', 0.15), seg(x1, y0, x1, y1, 'W', 0.15), seg(x1, y1, x0, y1, 'W', 0.15),
                seg(x0, y1, x0, y0, 'W', 0.15)]
    L += pad('A1', 10, 10, 'A', 'F.Cu') + pad('A2', 20, 10, 'A', 'B.Cu', 'rect', 0.5)
    L += [seg(10.002, 10.001, 10.6, 10, 'A'), via(10.6, 10, 'A')] + ring(9.6, 9.6, 11.0, 10.4)
    L += pad('C1', 10, 20, 'C', 'F.Cu', size=0.6) + pad('C2', 20, 20, 'C', 'B.Cu', 'rect', 0.5)
    L += [via(10.003, 20.002, 'C', 0.3, 0.15)] + ring(9.5, 19.5, 10.5, 20.5)
    L += pad('E1', 10, 30, 'E', 'F.Cu') + pad('E2', 20, 30, 'E', 'B.Cu', 'rect', 0.5)
    L += [seg(10.4, 30, 10.6, 30, 'E'), via(10.6, 30, 'E')] + ring(9.6, 29.6, 11.0, 30.4)
    L += pad('W1', 27, 37, 'W', 'F.Cu')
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
    b = os.path.join(td, 'off_centre.kicad_pcb')
    board(b)
    pcb = quiet(parse_kicad_pcb, b)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.1, track_width=0.15, via_size=0.45, via_drill=0.3,
                          grid_step=0.05)
    nets = [ids['A'], ids['C'], ids['E']]
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    routes, rep = pt.plan_routes(pcb, cfg, nets, base)
    boxed = set(rep['boxed'])

    def lands_on_b(nm):
        # (the route's first leg: every cell on B.Cu -- by way of the via, never on the walled F.Cu side)
        way = [p for w, *_e in routes.get(ids[nm]) or [] for p in w]
        return bool(way) and all(li == 1 for _gx, _gy, li in way)
    check('1. a pad whose stub begins 2 um off its centre: planned, by way of the stub\'s via',
          'A' not in boxed and lands_on_b('A'), f'boxed {sorted(boxed)}')
    check('2. a pad with a via in it 3 um off its centre: planned', 'C' not in boxed and lands_on_b('C'),
          f'boxed {sorted(boxed)}')
    way_e = [p for w, *_e in routes.get(ids['E']) or [] for p in w]
    hops_e = [(gx * 0.05, gy * 0.05) for (gx, gy, la), (_x, _y, lb) in zip(way_e, way_e[1:]) if la != lb]
    check('3. a pad whose stub stops short of it: not joined to it -- its way a via in the pad, not the stub\'s',
          'E' not in boxed and not lands_on_b('E') and hops_e
          and all(abs(x - 10) <= 0.25 and abs(y - 30) <= 0.25 for x, y in hops_e),
          f'boxed {sorted(boxed)}, layer changes at {hops_e}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
