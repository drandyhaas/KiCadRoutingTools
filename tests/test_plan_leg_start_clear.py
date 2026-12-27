#!/usr/bin/env python3
"""A leg of the route step's plan leaves, or reaches, a piece of its net's copper only at a cell open to the net
(py_router/plan_together.py: plan_routes' cells_of), as the router's own search does (#1546,
single_ended_routing._clear_launch_rows).

  python3 tests/test_plan_leg_start_clear.py

The plan's legs begin at any cell of the net's copper: the cell nearest each point along its tracks. For a track off
the grid -- a lane laid between two rows of an array's balls, its centre line a half pitch between them -- that cell
can lie toward another net's pad, inside the pad's reach, though the track itself stands clear of it. The leg's track
then begins there: measured in a chain, a 0.1 mm piece from (151.6, 88.0) to (151.6, 88.1) on a lane's end at
(151.59, 88.065), 0.065 mm from the next ball (0.1 mm clearance); check_drc and KiCad both graded it.

The rule: a cell of the piece that another net's reach closes is no place to leave or reach it; the nearest open
corner of the point's grid square is taken, welded to the point (the cell nearest the point is one corner of that
square, the others as near a weld). A point on the net's own pad keeps its cell.

1. the plan routes the net from its lane, and no leg of it begins inside the ball's reach;
2. the copper the plan draws for the net (route_results: what the route step lays for a net "routed by the plan")
   keeps the clearance from the ball -- on the old reading its weld to the lane ran 0.065 mm from it.
(The route step's own later passes may redraw such a net; the plan's copper is asked here, where the defect is.)
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

BAD, N = [], [0]
STEP, TRACK, CLR, VIA, DRILL = 0.1, 0.1, 0.1, 0.35, 0.15
BALL = (151.59, 88.39)                          # another net's ball, 0.35 mm
LANE = ((150.0, 88.065), (151.59, 88.065))      # the net's lane, between two rows, ending under the ball's column
REACH = 0.35 / 2 + CLR + TRACK / 2              # a track centre's reach from the ball: 0.325 mm


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path):
    """(148, 84)-(156, 92): net SIG -- a pad at the lane LANE's west end, the lane on the front copper, and a pad
    at (153, 86) (the plan takes a net of two pads or more); net S2 -- two pads (the plan plans two nets or none);
    net X -- the ball at BALL and a test point."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nets = {n: i + 1 for i, n in enumerate(['SIG', 'S2', 'X'])}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]
    for ref, x, y, net, size in (('P0', LANE[0][0], LANE[0][1], 'SIG', 0.6), ('P1', 153.0, 86.0, 'SIG', 0.6),
                                 ('P2', 149.0, 90.5, 'S2', 0.6),
                                 ('P3', 155.0, 90.5, 'S2', 0.6), ('B1', BALL[0], BALL[1], 'X', 0.35),
                                 ('P4', 149.0, 85.0, 'X', 0.6)):
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size {size} {size}) (layers "F.Cu" "F.Mask") '
              f'(net {nets[net]} "{net}") (uuid "{U()}"))', '\t)']
    (x1, y1), (x2, y2) = LANE
    L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "F.Cu") (net {nets["SIG"]}) '
             f'(uuid "{U()}"))')
    for (a, b), (c, d) in (((148, 84), (156, 84)), ((156, 84), (156, 92)), ((156, 92), (148, 92)),
                           ((148, 92), (148, 84))):
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


with tempfile.TemporaryDirectory() as td:
    b_in = os.path.join(td, 'in.kicad_pcb')
    board(b_in)

    # ---- 1: the plan's piece cells, read off its own report of the legs it lays
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    import plan_together as pt
    pcb = quiet(parse_kicad_pcb, b_in)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=list(pcb.board_info.copper_layers), clearance=CLR, track_width=TRACK, via_size=VIA,
                          via_drill=DRILL, grid_step=STEP)
    base = quiet(pt.plan_base, pcb, cfg, [ids['SIG'], ids['S2']])
    dbg = {}
    routes, _rep = quiet(pt.plan_routes, pcb, cfg, [ids['SIG'], ids['S2']], base, dbg=dbg)
    legs = routes.get(ids['SIG']) or []
    firsts = [(way[0][0] * STEP, way[0][1] * STEP) for way, _e, _f in legs]
    near = [p for p in firsts if math.hypot(p[0] - BALL[0], p[1] - BALL[1]) < REACH - 1e-6]
    check('1. the plan routes the net from its lane, and no leg of it begins inside the ball\'s reach',
          bool(legs) and not near, f'legs {len(legs)}, first cells {firsts}')

    # ---- 2: the plan's copper for the net, as the route step lays it, against the ball
    segs = pt.route_results(cfg, {ids['SIG']: legs})[ids['SIG']]['new_segments'] if legs else []

    def gap(sg):
        (ax, ay), (bx, by) = (sg.start_x, sg.start_y), (sg.end_x, sg.end_y)
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((BALL[0] - ax) * dx + (BALL[1] - ay) * dy) / (dx * dx + dy * dy)))
        return math.hypot(ax + t * dx - BALL[0], ay + t * dy - BALL[1]) - 0.35 / 2 - sg.width / 2
    close = [((round(sg.start_x, 3), round(sg.start_y, 3)), (round(sg.end_x, 3), round(sg.end_y, 3)), round(gap(sg), 3))
             for sg in segs if gap(sg) < CLR - 1e-6]
    check('2. the copper the plan draws for the net keeps the clearance from the ball', bool(segs) and not close,
          f'{len(segs)} segment(s); closer than {CLR}: {close}')

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
