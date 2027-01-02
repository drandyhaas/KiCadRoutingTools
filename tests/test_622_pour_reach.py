#!/usr/bin/env python3
"""Whether a track gets from a supply pad into its pour (awx/route_bus.py: _pour_reach): the rooms of all layers, joined wherever a via fits.

  python3 tests/test_622_pour_reach.py

1. rasters made up at random, one to six layers, places for a via many, few or none: the answer is that of a flood over the cells of every
   layer, which steps between the layers where a via fits; both answers come up, on one layer alone and only by way of a third;
2. the way asked for is there exactly then;
3. the grade (supply_cuts) asks for the board without the lanes only where a load is not reached on the board with them, and for those loads alone: one reached
   there is cut off, one that was not is none of the lanes'. And a load whose way is found point by point (awx/way_out.py) is asked of no raster.
"""
import os
import sys
from types import SimpleNamespace as NS

import numpy as np
from scipy import ndimage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router', 'py_placer')]
import route_bus as RB  # noqa: E402
from placement import reachability as reach  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def flood(rooms, via, seed, goal):
    """whether a flood from `seed` over the open cells `rooms` (a mask a layer) meets `goal`; between the layers at the cells `via`"""
    on = [s & r for s, r in zip(seed, rooms)]
    while True:
        new = [ndimage.binary_propagation(o, mask=r) for o, r in zip(on, rooms)]
        there = np.logical_or.reduce(new) & via
        new = [n | (there & r) for n, r in zip(new, rooms)]
        if all((n == o).all() for n, o in zip(new, on)):
            return any((n & g).any() for n, g in zip(new, goal))
        on = new


rng = np.random.default_rng(74)
STEP, WIDE, RUNG = RB.CAGE_STEP, 2 * RB.CAGE_VIEW, (0.1, 0.4, 0.1)
raster = {}
reach.field_items = RB._walls = lambda *_a: None
reach.slack_field = lambda _w, _net, L, *_a, **_k: (raster[L], None, raster['via'])
RB._tap_cells = lambda _view, w, h, _step: raster['tap'][:h, :w]
wrong, ways, tally = [], [], {}
for turn in range(120):
    layers = [f'L{i}' for i in range(int(rng.integers(1, 7)))]
    x, y = 6.0 * rng.random(2) - 3.0                                     # (the pour, off the pad at 0, 0)
    w, h = int((abs(x) + 0.5 + WIDE) / STEP) + 1, int((abs(y) + 0.5 + WIDE) / STEP) + 1
    block = int(rng.integers(8, 24))
    noise = lambda p: np.kron(rng.random((h // block + 1, w // block + 1)) < p, np.ones((block, block), bool))[:h, :w]      # noqa: E731
    open_ = [noise(rng.choice([0.4, 0.55, 0.7])) for _L in layers]
    raster.update({L: np.where(o, 1.0, 0.0) for L, o in zip(layers, open_)})
    raster['via'] = np.where(rng.random((h, w)) < rng.choice([0.0, 0.0005, 0.01]), 1.0, 0.0)
    raster['tap'] = noise(0.8)
    pad = NS(global_x=0.0, global_y=0.0, net_id=1, layers=['*.Cu'] if turn % 3 else [layers[0]])
    on = sorted({int(i) for i in rng.integers(0, len(layers), 2)})
    poly = [(x - 0.25, y - 0.25), (x + 0.25, y - 0.25), (x + 0.25, y + 0.25), (x - 0.25, y + 0.25)]
    pcb, polys = NS(board_info=NS(copper_layers=layers)), [(layers[i], poly) for i in on]
    x0, y0 = min(0.0, x - 0.25) - RB.CAGE_VIEW, min(0.0, y - 0.25) - RB.CAGE_VIEW
    seed, goal = np.zeros((h, w), bool), np.zeros((h, w), bool)
    seed[int(-y0 / STEP), int(-x0 / STEP)] = True
    from PIL import Image, ImageDraw
    im = Image.new('1', (w, h), 0)
    ImageDraw.Draw(im).polygon([((a - x0) / STEP - 0.5, (b - y0) / STEP - 0.5) for a, b in poly], fill=1)
    goal = np.array(im, dtype=bool)
    none = np.zeros((h, w), bool)
    starts, goals = [seed if turn % 3 or i == 0 else none for i in range(len(layers))], [goal if i in on else none for i in range(len(layers))]
    via = (raster['via'] > 0.5) & raster['tap']
    want = flood(open_, via, starts, goals)
    got = RB._pour_reach(pcb, pad, (), RUNG, polys)
    if got != want:
        wrong.append((turn, got, want))
    if (RB._pour_reach(pcb, pad, (), RUNG, polys, way=True) is not None) != want:
        ways.append(turn)
    k = 'no' if not want else 'on one layer' if flood(open_, none, starts, goals) else 'by vias'
    tally[k] = tally.get(k, 0) + 1
check('1. as a flood over every cell', not wrong, wrong[:5])
check('1. ...no, yes on one layer, yes by vias alone: each often', len(tally) == 3 and min(tally.values()) > 9, tally)
check('2. the way is there exactly then', not ways, ways[:5])

# ---- 3: an island with three loads, C1 on its balls' piece
import kicad_exact_fill as KF  # noqa: E402
import kicad_parser as KP  # noqa: E402
import way_out  # noqa: E402

square = [(0, 0), (10, 0), (10, 10), (0, 10)]
loads = {n: NS(component_ref=n, pad_number='1', global_x=float(k + 2), global_y=5.0, size_x=0.4, size_y=0.4, net_id=1, layers=['F.Cu']) for k, n in enumerate(('C1', 'C2', 'C3'))}
island = NS(nets={1: NS(name='V', pads=list(loads.values()))}, footprints={})
asked, by_points = [], []
RB._CageCrop = lambda pcb, _keep: pcb
way_out.Room = lambda *_a, **_k: NS(into=lambda pad, *_b: pad.component_ref in by_points)
RB.supply_islands = lambda _pcb: [('In1.Cu', 1, square, (0, 0, 10, 10))]
RB._balls_piece = lambda *_a: ([], [], {'pads': [loads['C1']], 'islands': [0]}, [('In1.Cu', [(40, 40), (41, 40), (41, 41)])])
RB._fixed_nets, RB._cut_box, RB._clip_box = (lambda *_a: ()), (lambda *_a: [0, 0, 1, 1]), (lambda *_a: [])
RB._bare_board = lambda _routed, _board, dst: asked.append('bare')
KP.parse_kicad_pcb = lambda path: NS(nets=island.nets, footprints={}, at=path)
KF.refill_islands_ex = lambda path: (asked.append('fill'), ({}, None))[1]


def reached(now, before):
    asked.clear()
    RB._pour_reach = lambda pcb, pad, *_a: (asked.append(pad.component_ref), pad.component_ref in (before if 'bare' in pcb.at else now))[1]
    return RB.supply_cuts('routed', 'board', log=lambda *_a: None, work='.')['cut'], list(asked)


check('3. every load is reached: nobody asks for the board without the lanes', reached(('C2', 'C3'), ()) == ([], ['fill', 'C2', 'C3']), asked)
check('3. ...one is not and was: it is cut off, and asked for alone', reached(('C2',), ('C3',)) == (['C3.1 (V)'], ['fill', 'C2', 'C3', 'bare', 'fill', 'C3']), asked)
check('3. ...and one that was not either', reached(('C2',), ()) == ([], ['fill', 'C2', 'C3', 'bare', 'fill', 'C3']), asked)
by_points.append('C2')
check('3. ...and one whose way is found point by point is asked of no raster', reached((), ('C2', 'C3')) == (['C3.1 (V)'], ['fill', 'C3', 'bare', 'fill', 'C3']), asked)
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
