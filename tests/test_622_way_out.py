#!/usr/bin/env python3
"""A pad's way is looked for point by point before the cage question's rasters are asked (awx/way_out.py, rust_router/src/way_out.rs; route_bus._caged_on).

  python3 tests/test_622_way_out.py

Small boards of four layers drawn at random: an array of balls, parts about it, lanes and vias of a bus and of other nets between them, a milled window, areas no track crosses, pads that ask more, holes.

1. what the question answers is what it answers with no way looked for, on the route step's map and by the rasters alone, with the vias on the array's sites as walls and without;
2. most pads' ways are found so, and none of a pad that the rasters or the map shut in;
3. a way from a pad into fill (route_bus.supply_cuts: a supply load's) is found only where the raster of that question reads one, and mostly found there;
4. arrays that do not fit one another are refused.
"""
import contextlib
import io
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router', 'tests')]
os.environ.pop('AWX_RULES', None)
import route_bus as rb  # noqa: E402
import way_out  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

BAD, N = [], [0]
CU, SIZES = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], (0.1, 0.3, 0.1)


def check(what, ok, got=None):
    N[0] += 1
    BAD.extend([] if ok else [what])
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(seed):
    """(the board, the nets of its bus)"""
    rng = np.random.default_rng(seed)
    u = lambda a, b: float(rng.uniform(a, b))           # noqa: E731
    bus, pads, nets, segs, vias = set(range(1, 9)), {'U1': []}, {}, [], []
    for k in range(25):                                 # (an array of 5 by 5, a ball in three a bus net's)
        net = k // 3 + 1 if k % 3 == 0 else 20 + k
        pads['U1'].append(make_pad(net, 8.0 + 0.8 * (k % 5), 8.0 + 0.8 * (k // 5), ref='U1', num=f'A{k}', net_name=f'N{net}', size_x=0.4, size_y=0.4, shape='circle'))
    for c in range(14):
        x, y, w = u(1.5, 18.5), u(1.5, 18.5), u(0.25, 0.6)
        if 7.0 < x < 12.2 and 7.0 < y < 12.2:
            continue
        ref, L = f'C{c}', CU[0] if c % 2 else CU[3]
        pads[ref] = [make_pad(20 + int(rng.integers(25)) if c % 5 else int(rng.integers(1, 9)), x + d, y, ref=ref, num=str(n), size_x=w, size_y=u(0.25, 0.9), layers=[L]) for n, d in ((1, 0.0), (2, 0.9))]
        if c == 3:
            pads[ref][0].local_clearance = 0.35
        if c == 4:
            for p in pads[ref]:
                p.layers, p.drill, p.pad_type = ['*.Cu'], 0.3 * w, 'thru_hole'
    hole = make_pad(0, u(2, 18), u(2, 6), ref='H1', num='', size_x=1.0, size_y=1.0, layers=['*.Cu'])
    hole.drill, hole.pad_type = 1.0, 'np_thru_hole'
    pads['H1'] = [hole]
    for k in range(int(rng.integers(60, 260))):          # (lanes that turn, half of them the bus's: walls; some with a via at the end)
        net, L, x, y, d = int(rng.integers(1, 9)) if k % 2 else 20 + int(rng.integers(25)), CU[int(rng.integers(4))], u(0.5, 19.5), u(0.5, 19.5), int(rng.integers(8))
        for _ in range(int(rng.integers(1, 5))):
            n, a = u(0.3, 5.0), d * np.pi / 4
            x1, y1 = float(np.clip(x + n * np.cos(a), 0.4, 19.6)), float(np.clip(y + n * np.sin(a), 0.4, 19.6))
            segs.append(make_seg(x, y, x1, y1, net_id=net, layer=L, width=0.1))
            x, y, d = x1, y1, d + int(rng.choice([-1, 1]))
        if k % 3 == 0:
            vias.append(make_via(x, y, net_id=net, size=float(rng.choice([0.3, 0.45])), drill=0.2))
    for p in pads['U1']:                                # (some balls have left by a stub and a via of their own)
        if p.net_id > 8 and rng.random() < 0.5:
            x, y = p.global_x + 0.4, p.global_y + 0.4
            segs.append(make_seg(p.global_x, p.global_y, x, y, net_id=p.net_id, layer=CU[0], width=0.1))
            vias.append(make_via(x, y, net_id=p.net_id, size=0.3, drill=0.15))
    for ps in pads.values():
        for p in ps:
            if p.net_id:
                nets.setdefault(p.net_id, make_net(p.net_id, f'N{p.net_id}', pads=[])).pads.append(p)
    for i in {o.net_id for o in segs + vias} - set(nets):
        nets[i] = make_net(i, f'N{i}', pads=[])
    info = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'}, copper_layers=CU, board_bounds=(0.0, 0.0, 20.0, 20.0))
    info.board_cutouts = [[(14.0, 14.0), (16.5, 14.0), (16.5, 15.0), (14.0, 15.0)]]
    info.keepouts = [dict(layers={CU[1]}, polygon=[(3.0, 13.0), (6.0, 13.0), (4.0, 16.0)], tracks_allowed=False, vias_allowed=False),
                     dict(layers={CU[0], CU[2]}, polygon=[(13.0, 3.0), (16.0, 3.0), (16.0, 5.0)], tracks_allowed=True, vias_allowed=False)]
    fps = {r: types.SimpleNamespace(reference=r, pads=ps, layer=CU[0], footprint_name='x', x=0.0, y=0.0, rotation=0.0, net_tie_groups=[], clearance=0.0) for r, ps in pads.items()}
    by_net = {i: n.pads for i, n in nets.items() if n.pads}
    return make_pcb(nets=nets, footprints=fps, segments=segs, vias=vias, board_info=info, pads_by_net=by_net), bus


real, found, asked, shut, wrong, never = rb._ways_found, 0, 0, 0, [], []
rb._route_grid = lambda pcb, first=False: GRID
for seed in range(24):
    pcb, bus = board(seed)
    keys = {r: [p.pad_number for p in f.pads if p.net_id and p.net_id not in bus and len(pcb.nets[p.net_id].pads) > 1] for r, f in pcb.footprints.items()}
    keys = {r: ns for r, ns in keys.items() if ns}
    fixed = bus if seed % 3 else set(pcb.nets)          # (every net's copper a wall, one time in three)
    for grid, sites, GRID in ((True, None, 0.1), (True, rb._array_sites(pcb, ['U1']) if seed % 2 else None, 0.05), (False, None, 0.1)):
        rb._ways_found = lambda *a, **k: {}
        with contextlib.redirect_stdout(io.StringIO()):
            plain = rb._caged_on(pcb, keys, fixed, SIZES, sites=sites, grid=grid)
        mine = []
        rb._ways_found = lambda *a, **k: mine.append(real(*a, **k)) or mine[-1]
        with contextlib.redirect_stdout(io.StringIO()):
            got = rb._caged_on(pcb, keys, fixed, SIZES, sites=sites, grid=grid)
        wrong += [(seed, grid, sorted(set(plain) ^ set(got)))] if plain != got else []
        free = {id(p): f'{r}.{p.pad_number}' for r, f in pcb.footprints.items() for p in f.pads}
        never += [(seed, grid, free[k]) for k, x in mine[0].items() if x == 3 and free[k] in plain]
        asked, found, shut = asked + sum(map(len, keys.values())), found + sum(x == 3 for x in mine[0].values()), shut + len(plain)
rb._ways_found = real
check('1. the question answers as it does with no way looked for', not wrong, wrong[:4])
check(f'2. of {asked} asked the way of {found} was found, of none of the {shut} that are shut in', not never and found > asked / 2 and shut > 50, (never[:4], found, asked, shut))
pours, loose, true = [], [], 0
for seed in range(12):
    pcb, bus = board(seed)
    fixed = set(pcb.nets) if seed % 4 else bus
    room = way_out.Room(rb._CageCrop(pcb, lambda o: o.net_id in fixed or rb._peer(o)), SIZES, rb.CAGE_STEP, rb.CAGE_VIEW, square=True)
    for k, p in enumerate([p for f in pcb.footprints.values() for p in f.pads if p.net_id and p.net_id not in bus][::3]):
        x, y, L = 2.0 + (5 * k + seed) % 14, 2.0 + (3 * k + seed) % 14, CU[1 + k % 2]
        fill = [(L, [(x, y), (x + 0.9, y), (x + 0.9, y + 0.4), (x + 0.4, y + 0.4), (x + 0.4, y + 0.8), (x, y + 0.8)])]
        plain, mine = rb._pour_reach(pcb, p, fixed, SIZES, fill), room.into(p, fill, *rb._fill_view(p, fill))
        true, loose = true + plain, loose + [(seed, p.component_ref, p.pad_number)] * (mine and not plain)
        pours += [(plain, mine)]
n = sum(mine for _p, mine in pours)
check(f'3. of {len(pours)} ways into fill {n} were found of the {true} there are, none where the raster reads none', not loose and n > true / 2 and true < len(pours), (loose[:4], n, true, len(pours)))
pcb, bus = board(0)
room = way_out.Room(rb._CageCrop(pcb, lambda o: o.net_id in bus), SIZES, 0.025, 4.0)
ball = next(p for p in pcb.footprints['U1'].pads if p.net_id > 8)
t, v, _hole = room.asked(0.025, 0.0)
walls, let = (room.a.seg_keep, room.a.via_keep), []
for what, its in (('a pad that is none', ([10 ** 6], t, 0.1)), ('a distance past the squares', ([room.row[id(ball)]], [9.0] * 6, 0.1)), ('points nowhere', ([room.row[id(ball)]], t, 0.0))):
    try:
        room.its.out(*walls, ball.net_id, its[0], [0], 4.0, its[1], v, 0.02, its[2], 100)
        let.append(what)
    except ValueError:
        pass
check('4. what does not fit is refused', not let, let)
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
