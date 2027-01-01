#!/usr/bin/env python3
"""#865: a rule that keeps every net away from a hundred pads costs seconds, not minutes.

A clearance rule about the parts of a sheet or a group is a region round each of
their pads, and a net shut in by some of them is asked for in hundreds of small
windows. Every window rasterised every region again and sorted its cells, and the
search for a via's place asked each region about each place, two million times:
two thirds of a route step of eight minutes on a board that takes half a minute
without the rule. The answers are the same as they were:

  1. a place on the grid is answered from the regions' rasters as `audit_items`
     answers for a via there, and one off the grid by `audit_items` itself;
  2. a window's cells of a region are what the window rasterised for itself, and
     a hundred windows rasterise a region no more often than one map;
  3. a set of cells comes sorted and once each, as columns;
  4. the search for a via's place finds the place it found when it asked the
     filter about every cell.

    python3 tests/test_865_many_regions.py
"""
import copy
import math
import os
import random
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import numpy as np  # noqa: E402
import net_keepouts as nk  # noqa: E402
import obstacle_map as om  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402
from routing_utils import cells_of  # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def region(rnd, k):
    """One round a pad somewhere on a board of 40 x 30 mm: 3 to 12 corners, some on the grid."""
    x, y, r, n = rnd.uniform(4, 36), rnd.uniform(4, 26), rnd.uniform(0.3, 2.5), rnd.randrange(3, 13)
    ring = [(x + r * math.cos(2 * math.pi * i / n), y + 0.6 * r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    if k % 3 == 0:
        ring = [(round(a, 1), round(b, 1)) for a, b in ((x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r))]
    return dict(name=f'r{k}', rule='far', polygon=ring, holes=[], layers={'B.Cu'} if k % 2 else {'F.Cu', 'B.Cu'},
                clearance=rnd.choice((0.0, 0.4, 1.2)), part_clearance=True, tracks_allowed=False, vias_allowed=False,
                nets=frozenset({'N1', 'N2'} - {f'N{1 + k % 4}'}))


def board(regions):
    pcb = SimpleNamespace(nets={i: SimpleNamespace(name=f'N{i}') for i in (1, 2)},
                          board_info=SimpleNamespace(copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'], board_bounds=(0, 0, 40, 30)))
    nk.attach(pcb, regions)
    return pcb


def the_sites():
    print('1. a place for a via')
    asked = []
    real = nk.audit_items
    for seed, step, size in ((1, 0.1, 0.5), (2, 0.05, 0.3), (3, 0.025, 0.45)):
        rnd = random.Random(seed)
        pcb = board([region(rnd, k) for k in range(40)])
        ruled = [k for k in pcb._net_keepouts if nk.binds(k, 'N1')]
        on = [(rnd.randrange(int(40 / step)) * step, rnd.randrange(int(30 / step)) * step) for _ in range(6000)]
        off = [(rnd.uniform(0, 40), rnd.uniform(0, 30)) for _ in range(300)]
        want = [next(real(pcb, (), (SimpleNamespace(x=x, y=y, size=size, layers=[], net_id=1),), ruled), None) is None
                for x, y in on + off]
        may = nk.via_site_filter(pcb, 1, size, grid_step=step)
        nk.audit_items = lambda *a, **k: asked.append(1) or real(*a, **k)
        try:
            got = [may(x, y) for x, y in on]
            n_on = len(asked)
            got += [may(x, y) for x, y in off]
        finally:
            nk.audit_items = real
        ok(f'{len(want)} places at {step:g} mm, {want.count(False)} of them in a region: as audit_items has it',
           got == want and want.count(False) > 300, sum(a != b for a, b in zip(got, want)))
        ok('... those on the grid without asking it', n_on == 0 and len(asked) > 0, (n_on, len(asked)))
        asked.clear()
    holed = board([dict(region(random.Random(4), 1), polygon=[(5, 5), (15, 5), (15, 15), (5, 15)], clearance=0.0,
                        holes=[[(8, 8), (12, 8), (12, 12), (8, 12)]], nets=frozenset({'N1'}))])
    may = nk.via_site_filter(holed, 1, 0.5, grid_step=0.1)
    ok('a region with a hole in it: free in the hole, not in the ring', may(10.0, 10.0) and not may(6.0, 6.0))
    ok('no region for the net: no filter', nk.via_site_filter(holed, 2, 0.5, grid_step=0.1) is None)


def the_windows():
    print('2. the windows')
    rnd, calls, real = random.Random(7), [], om._banded_edge_distance_rows
    regions = [region(rnd, k) for k in range(12)]
    pcb, cfg = board(regions), GridRouteConfig(grid_step=0.05, track_width=0.2, clearance=0.1, via_size=0.5, layers=['F.Cu', 'B.Cu'])
    seen, bad, met = [], 0, 0
    for n in range(101):
        w, (x, y) = copy.copy(pcb), (rnd.uniform(2, 38), rnd.uniform(2, 28))
        w.board_info, w._net_keepout_cells = copy.copy(pcb.board_info), {}
        if n:
            w.board_info.board_bounds = (x - 4, y - 4, x + 4, y + 4)
        for its in [(k,) for k in range(12)] + [(0, 5, 7)]:
            om._banded_edge_distance_rows = lambda *a: calls.append(1) or real(*a)
            try:
                got = [cells_of(c) for c in nk._columns_for(w, its, cfg)]
            finally:
                om._banded_edge_distance_rows = real
            # (what the window rasterised for itself)
            rec = nk._Recorder()
            nk._stamper(w, its)(rec, cfg)
            want = [np.unique(np.concatenate([cells_of(c) for c in r]), axis=0) if r else np.empty((0, w_), dtype=np.int32) for r, w_ in ((rec.cells, 3), (rec.vias, 2))]
            bad += not all(np.array_equal(np.unique(g, axis=0), v) and len(g) == len(v) and g.dtype == np.int32
                           for g, v in zip(got, want))
            met += len(want[0]) > 0
        seen.append(len(calls))
    ok(f'{met} pieces of regions, one and three at a time, in a board and {len(seen) - 1} windows: as each rasterised it',
       met > 200 and bad == 0, (met, bad))
    ok('... each region rasterised once for a track and once for a via', seen[0] == seen[-1] == 2 * len(regions),
       (seen[0], seen[-1]))
    nk.attach(pcb, [region(rnd, k) for k in range(2)])
    ok('other regions attached: none of the old ones is handed out', '_net_keepout_kept' in pcb.__dict__
       and not pcb._net_keepout_kept and len(nk._columns_for(pcb, (0,), cfg)[1]) > 0)


def the_cells():
    print('3. the cells')
    rnd = np.random.default_rng(3)
    for what, parts in (
            ('a region\'s, two layers', [np.array([(x, y, l) for x in range(30) for y in range(40)], dtype=np.int32)
                                        for l in (0, 2)]),
            ('overlapping ones', [rnd.integers(-50, 60, (4000, 3)).astype(np.int32) % 40 for _ in range(3)]),
            ('far apart', [rnd.integers(-90000, 90000, (500, 3)).astype(np.int32) for _ in range(2)]),
            ('a single one', [np.array([[5, -7, 1]], dtype=np.int32)])):
        got, want = nk.joined_columns(map(nk.columns_of, parts), 4), np.unique(np.concatenate(parts), axis=0)
        ok(f'{what}: once each, in order', np.array_equal(cells_of(got), want[np.lexsort(want.T[[1, 0, 2]])]) and got.dtype == np.int32, (got.shape, want.shape))
    ok('none', nk.joined_columns([], 4).shape == (0, 4))


def the_search():
    print("4. a via's place")
    from kicad_parser import Pad
    from route_planes import find_via_position
    cfg, coord = GridRouteConfig(via_size=0.5, grid_step=0.05), GridCoord(0.05)
    cells = sorted(((x, y) for x in range(-160, 161) for y in range(-160, 161)), key=lambda c: (c[0] ** 2 + c[1] ** 2, c))
    ground = SimpleNamespace(is_via_blocked=lambda gx, gy: abs(gx) < 12 and abs(gy) < 12,
                             open_via_cells_within=lambda gx, gy, r: [c for c in cells if not ground.is_via_blocked(*c)])
    pad = Pad(component_ref='U1', pad_number='1', global_x=0.0, global_y=0.0, local_x=0.0, local_y=0.0, size_x=0.6,
              size_y=0.6, shape='rect', layers=['F.Cu'], net_id=1, net_name='N1')
    asked = []

    def may(x, y):
        asked.append((x, y))
        return x + y > 3.0 and math.floor(x * 7) % 3 == 0
    # (every cell put to the filter, as it was: the nearest that passes)
    want = next((c for c in cells if not ground.is_via_blocked(*c) and may(*coord.to_float(*c))), None)
    asked.clear()
    got = find_via_position(pad, ground, coord, 8.0, config=cfg, position_filter=may)
    ok('the nearest that passes the filter', got == coord.to_float(*want), (got, coord.to_float(*want)))
    n = len([c for c in cells if not ground.is_via_blocked(*c)])
    ok('... and no place the map has closed, nor one beside a place found, is put to it',
       len(asked) < n and all(not ground.is_via_blocked(*coord.to_grid(*p)) for p in asked), (len(asked), n))

    # (two filters, one of which answers for arrays: that one is asked once, the other for what it leaves)
    def east(x, y):
        return x > 1.0
    left, sizes = [], []
    east.many = lambda xs, ys: (sizes.append(len(xs)), xs > 1.0)[1]
    want = next(c for c in cells if not ground.is_via_blocked(*c) and east(*coord.to_float(*c)) and may(*coord.to_float(*c)))
    got = find_via_position(pad, ground, coord, 8.0, config=cfg, position_filter=[
        east, lambda x, y: (left.append(x), may(x, y))[1]])
    ok('two filters, one of them for all places at once', got == coord.to_float(*want) and sizes == [n] and len(left) > 99 and min(left) > 1.0,
       (got, coord.to_float(*want), sizes, len(left)))
    want = next(c for c in cells if not ground.is_via_blocked(*c) and east(*coord.to_float(*c)))
    ok('... and that one alone', find_via_position(pad, ground, coord, 8.0, config=cfg, position_filter=east) == coord.to_float(*want))


def main():
    for part in (the_sites, the_windows, the_cells, the_search):
        part()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
