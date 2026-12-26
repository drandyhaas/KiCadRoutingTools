#!/usr/bin/env python3
"""Where the bus step says a lane may run, the router's own map says so too (awx/round_room.py Beside; py_router/obstacle_map.py).

  python3 tests/test_622_beside_is_the_routers_map.py

Every reader in the bus step -- the search for the ends, the passages the solve counts, the audit, the polish -- asks Beside
what stands on the board. The lanes are laid by the router, on its own map. On a made board with a pad of every shape, turned
and not, a drilled one, a bare hole, a pad with a clearance of its own, tracks, a via, keep-out areas and a cut-out, at every
point of the router's grid and on every layer:
1. no point Beside gives a lane is shut on the router's map;
2. a point the router has free and Beside has not lies within half a grid step of what a lane may have: the step the lanes are
   planned off the grid by, and nothing more."""
import contextlib
import io
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
for d in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(HERE, '..', d))

import numpy as np  # noqa: E402
import board_rules  # noqa: E402
import round_room  # noqa: E402
import rules  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from obstacle_map import build_base_obstacle_map  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

CLR, TRK, EDGE, GRID = 0.1, 0.1, 0.3, 0.05
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
AREA = '''  (zone (net 0) (net_name "") (layers "{lay}") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)
    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))
    (polygon (pts {pts})))
'''
PADS = [('rect', 1.2, 0.6, 0), ('rect', 1.2, 0.6, 30), ('roundrect', 1.2, 0.6, 0), ('roundrect', 0.9, 0.9, 45), ('oval', 1.4, 0.5, 90), ('oval', 1.4, 0.5, 20), ('circle', 0.8, 0.8, 0)]


def board():
    pads = ''.join(f'    (pad "{i + 1}" smd {shape} (at {2.2 * i} 0 {turn}) (size {w} {h}) (layers "{"B.Cu" if i % 2 else "F.Cu"}") (roundrect_rratio 0.25) (net 2 "B"))\n'
                   for i, (shape, w, h, turn) in enumerate(PADS))
    more = ('    (pad "8" thru_hole circle (at 0 3) (size 1.1 1.1) (drill 0.6) (layers "*.Cu" "*.Mask") (net 2 "B"))\n'
            '    (pad "9" smd rect (at 3 3) (size 0.8 0.8) (layers "F.Cu") (clearance 0.35) (net 2 "B"))\n'
            '    (pad "" np_thru_hole circle (at 6 3) (size 1 1) (drill 1) (layers "*.Cu" "*.Mask"))\n')
    notch = '(xy 10 8) (xy 14 8) (xy 14 12) (xy 13 12) (xy 13 9) (xy 10 9)'
    return ('(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n'
            '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))\n'
            '  (net 0 "") (net 1 "A") (net 2 "B")\n  (footprint "t:Q" (layer "F.Cu") (at 3 3)\n    (property "Reference" "Q1" (at 0 -4) (layer "F.SilkS"))\n' + pads + more + '  )\n'
            + AREA.format(lay='In1.Cu', pts=notch) +
            '  (segment (start 2 9) (end 8 11) (width 0.2) (layer "F.Cu") (net 2) (uuid "s1"))\n  (segment (start 2 11) (end 6 11) (width 0.3) (layer "B.Cu") (net 2) (uuid "s2"))\n'
            '  (via (at 8 8) (size 0.5) (drill 0.25) (layers "F.Cu" "B.Cu") (net 2) (uuid "v1"))\n'
            '  (gr_rect (start 0 0) (end 20 14) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n'
            '  (gr_rect (start 16 8) (end 18 9) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')


BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- {got}'))


with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(board())
    pcb = parse_kicad_pcb(path)
    cfg = GridRouteConfig(track_width=TRK, clearance=CLR, via_size=0.45, via_drill=0.2, grid_step=GRID, layers=LAYERS, board_edge_clearance=EDGE)
    obs = build_base_obstacle_map(pcb, cfg, [1], 0.0, static_base=True)
rules.install(rules.Rules(clearance=CLR, track=TRK, via_size=0.45, via_drill=0.2, edge_clearance=EDGE))
B = round_room.Beside(pcb, LAYERS, TRK, CLR, GRID, 0.0, edge=board_rules.edge_clear(pcb))
ask = (obs.unwrap() if hasattr(obs, 'unwrap') else obs).is_blocked
grid = np.array([(i, j) for i in range(1, int(20 / GRID)) for j in range(1, int(14 / GRID))])
room = B.spare(grid * GRID)[0]
shut = np.array([[ask(int(i), int(j), k) for k in range(len(LAYERS))] for i, j in grid], bool)
at = lambda bad: [(round(float(grid[p][0] * GRID), 2), round(float(grid[p][1] * GRID), 2), LAYERS[k], round(float(room[p, k]), 3)) for p, k in np.argwhere(bad)[:6]]      # noqa: E731
check('0. the board has something to say', shut.any(0).all() and (~shut).any(0).all() and len(grid) > 100000, shut.sum(0))
check('1. nothing Beside gives a lane is shut to the router', not (shut & (room > 1e-9)).any(), ((shut & (room > 1e-9)).sum(), at(shut & (room > 1e-9))))
slack = GRID / 2 * math.sqrt(2) + 1e-9
check('2. what the router has and Beside has not is the half step a lane is planned off the grid by', not (~shut & (room < -slack)).any(), ((~shut & (room < -slack)).sum(), at(~shut & (room < -slack))))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
