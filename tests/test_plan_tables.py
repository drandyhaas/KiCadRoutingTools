#!/usr/bin/env python3
"""THE TABLES OF THE ROUTES PLANNED TOGETHER (rust_router/src/cell_table.rs): a number for each cell of the board, kept in tiles.

Most of a board is one number in most of the tables the plan keeps -- nothing stands there, nothing was fought over --, and such a tile is that
number alone. As arrays of the board's size they were 1.2 GB on a board of 73 million cells.

1. a table does what an array does: random numbers laid, added, put and taken, on boards that are no whole number of tiles;
2. ...numbers of every width, below 0 too, and a tile back at one number takes no room again;
3. the cells of a keep-out: added, joined, asked for;
4. a cell past the board, tables of two boards, a list of another length: refused.

And what only some nets' searches read is told each search beside the tables of all: 100 x 20 mm, A (1 mm wide) at the left pays for the ground
across its way, past a wall; C (0.6 mm) at the right; B is as wide as the run.

5. A's searches are told the price where net_keepouts.priced has it, and no other net's are;
6. the wall and B's pad are dear to A, its own pad and free ground are not; the nets of the run's width are told of no such ground;
7. the plan is the one that the search in Python finds;
8. where ten nets fight for the ground of one gap over many rounds, five of them payers, that ground is dearer each round and every net has its way.

  python3 tests/test_plan_tables.py          (about 2 s)
"""
import contextlib
import io
import os
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'rust_router', 'tests')]
try:
    from grid_router import CellMask, CellTable
except ImportError:
    print('SKIP: the crate has no CellTable')
    sys.exit(77)
from test_narrow_places import text                                      # noqa: E402

BAD = []
PRICE = 2.0


def check(what, ok, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        BAD.append(what)


def refuses(what, call, why):
    try:
        call()
    except (IndexError, ValueError, OverflowError) as e:
        return check(what, why in str(e), e)
    check(what, False, 'no word of it')


def as_arrays():
    rnd, wrong = np.random.default_rng(5), []
    for nl, h, w in ((1, 1, 1), (2, 32, 32), (3, 33, 31), (4, 70, 129), (1, 200, 64)):
        for most in (3, 300, 70000):
            tab, a = CellTable(nl, h, w), rnd.integers(-most if most > 3 else 0, most, (nl, h, w), dtype=np.int32)
            a[:, : h // 2] = 7
            for li in range(nl):
                tab.lay(li, a[li])
            a, n = a.reshape(-1), nl * h * w
            for k in range(30):
                u = np.unique(rnd.integers(0, n, rnd.integers(1, max(n // 3, 2)))).astype(rnd.choice((np.int32, np.int64)))
                if k % 3 == 0:
                    x = int(rnd.integers(-5, 40))
                    tab.add(u, x)
                    a[u] += x
                elif k % 3 == 1:
                    its = rnd.integers(0, most, len(u)).astype(np.int32)
                    tab.put(u, its)
                    a[u] = its
                else:
                    tab.put(u.tolist(), -1)
                    a[u] = -1
                if not np.array_equal(tab.take(u), a[u]) or tab.any(u) != a[u].any():
                    wrong.append((nl, h, w, most, k))
            if not np.array_equal(tab.take(np.arange(n)), a) or [tab[int(u)] for u in u[:9]] != a[u[:9]].tolist() or len(tab) != n:
                wrong.append((nl, h, w, most, 'whole'))
    check('1. a table is the array of the same numbers, whatever is done to it', not wrong, wrong[:4])
    tab = CellTable(4, 400, 300)
    least, way, size = tab.nbytes, np.arange(50 * 300 + 40, 50 * 300 + 90), []         # (a way through two tiles)
    for x in (1, 254, 1, 70000, -70256):
        tab.add(way, x)
        size.append(tab.nbytes - least)
    check('2. a byte a cell, two and four as its numbers grow, and nothing where they are all the same again', size == [2048, 2048, 4096, 8192, 0] and least < 10000, (size, least))
    mask, more, n = CellMask(3, 50, 70), CellMask(3, 50, 70), 3 * 50 * 70
    a, b = (np.unique(rnd.integers(0, n, k)) for k in (400, 90))
    mask.add(a)
    more.add(b)
    alone = np.flatnonzero(mask.take(np.arange(n)))
    mask.join(more)
    check('3. the cells of a keep-out, and of two together', np.array_equal(alone, a) and np.array_equal(np.flatnonzero(mask.take(np.arange(n))), np.union1d(a, b))
          and mask[int(b[0])] and not CellMask(3, 50, 70)[5])
    refuses('4. a cell past the board', lambda: tab.take([4 * 400 * 300]), 'of 480000')
    refuses('4. ...and one before it', lambda: tab.add([-1], 1), 'cell -1')
    refuses('4. a layer of another board', lambda: tab.lay(0, np.zeros((300, 400), np.int32)), 'for 400 rows of 300')
    refuses('4. a number more than the cells named', lambda: tab.put([1, 2], [3, 4, 5]), '3 numbers for 2 cells')
    refuses('4. the keep-outs of two boards', lambda: mask.join(CellMask(3, 50, 71)), 'not of one board')


def board(names, pads, size, **cfg):
    """(the board with these pads, its nets' ids, the run's configuration)"""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    with tempfile.TemporaryDirectory(prefix='t_tables_') as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text(names, pads, size=size))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    return pcb, ids, GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.25, via_size=0.6, via_drill=0.3, grid_step=0.1,
                                     power_net_widths={ids[n]: w for n, w in cfg.items()})


def pays(pcb, name, x0, x1, side):
    """the ground from x0 to x1 dearer to the nets SIDE by PRICE a step"""
    import net_keepouts
    net_keepouts.attach(pcb, [{'name': name, 'rule': None, 'polygon': [(x0, 2), (x1, 2), (x1, 18), (x0, 18)], 'holes': [], 'layers': {'F.Cu', 'B.Cu'}, 'tracks_allowed': False,
                               'vias_allowed': False, 'nets': frozenset(), 'clearance': 0.0, 'wish': True, 'side': frozenset(side), 'dearer': PRICE}])


def plan(pcb, cfg, want, **kw):
    import plan_together as pt
    from obstacle_map import build_base_obstacle_map
    with contextlib.redirect_stdout(io.StringIO()):
        return pt.plan_routes(pcb, cfg, want, build_base_obstacle_map(pcb, cfg, want), **kw)[0]


def beside():
    import grid_router
    import net_keepouts
    from routing_utils import cells_of
    pcb, ids, cfg = board(['A', 'B', 'C', 'W'], [
        ('A1', 'A', 5, 10, 1.2, 1.2, 0), ('A2', 'A', 15, 10, 1.2, 1.2, 0), ('B1', 'B', 5, 5, 1, 1, 0), ('B2', 'B', 15, 5, 1, 1, 0), ('C1', 'C', 80, 10, 1, 1, 0),
        ('C2', 'C', 90, 10, 1, 1, 0), ('W1', 'W', 10, 13, 1, 1, 0), ('W2', 'W', 60, 3, 1, 1, 0)], (100, 20), A=1.0, C=0.6)
    pays(pcb, 'across the way', 9, 11, ['A'])
    want, asked, dbg, real = [ids[n] for n in 'ABC'], [], {}, grid_router.plan_search

    def seen(own, *a, **k):
        every, more, near = np.arange(len(own)), k['besides'], k['tight']
        asked.append((a[7], more and more[1][more[0].take(every)], near and near[1][near[0].take(every)]))
        return real(own, *a, **k)
    grid_router.plan_search = seen
    try:
        routes = plan(pcb, cfg, want, dbg=dbg)
    finally:
        grid_router.plan_search = real
    w, h, i0, j0 = (dbg[k] for k in ('W', 'H', 'I0', 'J0'))
    price = np.zeros((2, h, w))
    for cells, _places, much in net_keepouts.priced(pcb, (ids['A'],), cfg):
        for i, j, layer in cells_of(cells).tolist():
            if 0 <= i - i0 < w and 0 <= j - j0 < h:
                price[layer, j - j0, i - i0] = much
    _nid, more, near = next(q for q in asked if q[0] == ids['A'])
    check('5. the price where the ground is dearer, told of A alone', price.max() == PRICE and np.array_equal(more.reshape(price.shape), price)
          and all(q[1] is None for q in asked if q[0] != ids['A']), (price.max(), {q[0] for q in asked if q[1] is not None}))
    reads = [int(near.reshape(price.shape)[0, round(y / 0.1) - j0, round(x / 0.1) - i0]) for x, y in ((10, 13), (5, 5), (5, 10), (7.5, 8))]
    check("6. the wall and B's pad are dear to A, its own pad and the ground between are not", reads == [-1, -1, ids['A'], 0], (reads, ids))
    check('6. ...and the net of the run\'s width is told of none', {q[0] for q in asked if q[2] is not None} == {ids['A'], ids['C']})
    check('7. the plan is the one of the search in Python', routes == plan(pcb, cfg, want, search='py') and len(routes) == 3, {n: len(routes.get(i, ())) for n, i in ids.items()})

    names, across = [f'N{k}' for k in range(10)], (6, 8, 9, 7, 5, 3, 0, 4, 1, 2)
    pcb, ids, cfg = board([*names, 'W'], [p for k, n in enumerate(names) for p in ((f'L{k}', n, 3, 3 + 1.7 * k, 1, 1, 0), (f'R{k}', n, 37, 3 + 1.7 * across[k], 1, 1, 0))] + [
        ('W1', 'W', 20, 4.5, 2, 9, 0), ('W2', 'W', 20, 15.5, 2, 9, 0)], (40, 20))
    pays(pcb, 'the gap', 16, 24, names[::2])
    want, fought = [ids[n] for n in names], []

    def count(own, *a, **k):
        fought.append(int(a[3][0].take(np.arange(len(own))).max()))         # (four times how often)
        return real(own, *a, **k)
    grid_router.plan_search = count
    try:
        routes = plan(pcb, cfg, want)
    finally:
        grid_router.plan_search = real
    check('8. ten nets that fight for one gap have their ways, what they fought over dearer each round', len(routes) == len(names) and len(fought) > 15 and max(fought) >= 8,
          (len(routes), len(fought), max(fought)))


as_arrays()
beside()
print(f'{len(BAD)} FAILED' if BAD else 'all checks passed')
sys.exit(1 if BAD else 0)
