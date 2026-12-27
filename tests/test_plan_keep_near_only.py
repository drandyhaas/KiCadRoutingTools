#!/usr/bin/env python3
"""What the route step's plan keeps is judged AS DRAWN against the routes kept before it only where the two come near
(py_router/plan_together.py, plan_routes' keep: each route's box against each kept route's, within the widest reach the
judge reads).

  python3 tests/test_plan_keep_near_only.py

The judge asks every run of a new route against every run of every route kept before it: on a board of 378 routes it
was a quarter of the plan's time. Copper further apart than the widest reach on either axis is further apart than
every reach, so a route whose box stands that far from a kept route's is clear of it -- the judge would say so.

On two layers, four nets each from one pad to another 20 mm off, their routes 8 mm apart:
1. every route is kept, none left close;
2. the judge (_box_apart, then _seg_dist) is never asked of two of those routes;
3. two nets whose routes run side by side are still judged against each other.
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


def board(path, rows):
    """(0, 0)-(30, 60), F.Cu and B.Cu: a net per row y, a pad at (5, y) and one at (25, y)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {f'N{k}': k + 1 for k in range(len(rows))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]

    def pad(ref, x, y, net):
        return [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
                f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
                f'\t\t(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {nets[net]} "{net}") (uuid "{U()}"))',
                '\t)']
    for k, y in enumerate(rows):
        L += pad(f'P{k}a', 5, y, f'N{k}') + pad(f'P{k}b', 25, y, f'N{k}')
    for (x1, y1), (x2, y2) in (((0, 0), (30, 0)), ((30, 0), (30, 60)), ((30, 60), (0, 60)), ((0, 60), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def plan(td, name, rows):
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import plan_together as pt
    b = os.path.join(td, f'{name}.kicad_pcb')
    board(b, rows)
    pcb = quiet(parse_kicad_pcb, b)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.1, track_width=0.15, via_size=0.45, via_drill=0.3,
                          grid_step=0.05)
    nets = sorted(i for i, n in pcb.nets.items() if n.name)
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    asked = []
    # the judge: the two segments' boxes, where the plan reads them first, then their distance
    judges = {n: getattr(pt, n) for n in ('_box_apart', '_seg_dist') if hasattr(pt, n)}

    def counted(fn):
        def judged(*a):
            asked.append(a)
            return fn(*a)
        return judged
    for n, fn in judges.items():
        setattr(pt, n, counted(fn))
    try:
        routes, rep = pt.plan_routes(pcb, cfg, nets, base, rounds=1)
    finally:
        for n, fn in judges.items():
            setattr(pt, n, fn)
    return routes, rep, asked


with tempfile.TemporaryDirectory() as td:
    routes, rep, asked = plan(td, 'far', [10, 18, 26, 34])
    check('1. four routes 8 mm apart: every one kept, none left close',
          len(routes) == 4 and not rep['close'] and not rep['boxed'], f'{len(routes)} kept, close {rep["close"]}')
    check('2. the judge never asked of two of them', not asked, f'{len(asked)} judgement(s)')
    routes, rep, asked = plan(td, 'near', [10, 10.5])
    check('3. two routes side by side: judged against each other', len(asked) > 0 and len(routes) + len(
        rep['close']) + len(rep['shared']) == 2, f'{len(asked)} judgement(s), {len(routes)} kept')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
