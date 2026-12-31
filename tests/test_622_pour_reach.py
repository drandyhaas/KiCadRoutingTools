#!/usr/bin/env python3
"""Whether a track gets from a supply pad into its pour (awx/route_bus.py: _pour_reach): the rooms of all layers, joined wherever a via fits.

  python3 tests/test_622_pour_reach.py

1. rasters made up at random, one to six layers, places for a via many, few or none: the answer is that of a flood over the cells of every
   layer, which steps between the layers where a via fits; both answers come up, on one layer alone and only by way of a third;
2. the way asked for is there exactly then.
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
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
