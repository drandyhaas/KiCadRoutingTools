#!/usr/bin/env python3
"""The route step's plan searches a leg in a window round its targets and its net's copper NEAR them (py_router/
plan_together.py window), and a leg with no way there in the widest window of all its copper, as before.

  python3 tests/test_plan_near_window.py

A leg's sources are all of its net's copper: a lane an earlier step laid, the legs a rail's route laid before. Its
window was the box of all of them, so a stub from a long lane's end to a pad 1-2 mm off searched a box the lane's
length -- grown to four times its margin when the rounds could not settle it, the whole board, ~10 s a search.

1. a stub from a 20 mm lane's end to a pad 1.25 mm past it is searched in a window round the pad and the lane's end,
   not the lane's length (the window the search is given, read off the call);
2. its way is found, short;
3. a leg whose only way runs round a wall far past its near window -- no way there -- is asked again in the window of
   all its copper and found there: the plan routes it, round the wall;
4. ...and the change detector for 3: its first window was the near one, with no way in it.

Needs the crate's plan_search; exits 77 without it.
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
TRACK = CLEAR = 0.15
STEP = 0.1


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path):
    """one layer, (0, 0)-(40, 45): net S a lane (2, 10)-(22, 10) from its pad S1, its pad S2 at (23.5, 10); net L a lane
    (2, 20)-(22, 20) from its pad L1, its pad L2 at (22, 25) inside a wall of net W -- tracks (18, 22)-(26, 22),
    (18, 22)-(18, 34), (26, 22)-(26, 34) -- open at the top"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {'S': 1, 'L': 2, 'W': 3}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]
    for ref, x, y, net in (('S1', 2, 10, 'S'), ('S2', 23.5, 10, 'S'), ('L1', 2, 20, 'L'), ('L2', 22, 25, 'L'),
                           ('W1', 36, 42, 'W')):
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net {nets[net]} "{net}") (uuid "{U()}"))',
              '\t)']
    for x1, y1, x2, y2, net in ((2, 10, 22, 10, 'S'), (2, 20, 22, 20, 'L'),
                                (18, 22, 26, 22, 'W'), (18, 22, 18, 34, 'W'), (26, 22, 26, 34, 'W')):
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "F.Cu") (net {nets[net]}) '
                 f'(uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((0, 0), (40, 0)), ((40, 0), (40, 45)), ((40, 45), (0, 45)), ((0, 45), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


try:
    import grid_router
    real = grid_router.plan_search
except (ImportError, AttributeError):
    print('SKIP: the crate has no plan_search')
    sys.exit(77)

with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import plan_together as pt
    b = os.path.join(td, 'near.kicad_pcb')
    board(b)
    pcb = quiet(parse_kicad_pcb, b)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3,
                          grid_step=STEP)
    wins = {}

    def spy(*a):
        # (the window the search is given: its last argument, (i0, j0, i1, j1) on the plan's grid)
        got = real(*a)
        wins.setdefault(a[9], []).append((a[-1], got is not None))
        return got
    grid_router.plan_search = spy
    try:
        nets = [ids['S'], ids['L']]
        base = quiet(build_base_obstacle_map, pcb, cfg, nets)
        routes, rep = pt.plan_routes(pcb, cfg, nets, base)
    finally:
        grid_router.plan_search = real

    (i0, j0, i1, j1), _found = wins[ids['S']][0]
    check('1. a stub from a 20 mm lane\'s end to a pad 1.25 mm past it: a window round the pad and the lane\'s end',
          (i1 - i0) * STEP < 20.0, f'window {(i1 - i0) * STEP:.1f} x {(j1 - j0) * STEP:.1f} mm')
    legs = routes.get(ids['S']) or []
    n_cells = sum(len(w) for w, *_e in legs)
    check('2. ...its way found, short', bool(legs) and n_cells * STEP < 5.0, f'{n_cells} cells')
    way = [p for w, *_e in routes.get(ids['L']) or [] for p in w]
    check('3. a leg with no way in its near window is found in the window of all its copper, round the wall',
          bool(way) and max(gy for _gx, gy, _li in way) * STEP > 34.0,
          f'{len(way)} cells, highest y {max((gy for _gx, gy, _li in way), default=0) * STEP:.1f} mm')
    first, found0 = wins[ids['L']][0]
    check('4. ...its first window the near one, with no way in it',
          not found0 and first[3] * STEP < 34.0, f'first window to y {first[3] * STEP:.1f} mm, found {found0}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
