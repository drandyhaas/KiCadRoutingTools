#!/usr/bin/env python3
"""What only some nets' searches read is put together for each search in its own window (plan_together's `in_window`), or kept as it changes (`history_is`).

The crate's search takes tables of the board's size and reads its window of them. The price of the ground a net pays for, and the room that a
net of its own width has not, were tables of the whole board for each such net and width: on a board of 15 million cells 2.5 GB, and a quarter
of the plan's time went into adding whole boards. The price goes on the history once now, on each cell again as that changes: added in every
search's window it took as long as the searches.

Two layers, 100 x 20 mm: A (1 mm wide) at the left pays for the ground across its way, past a wall; C (0.6 mm) at the right; B is as wide as the run.

1. A's first search reads the price where net_keepouts.priced has it, and nothing dearer elsewhere in its window;
2. ...the wall and B's pad as dear to it, its own pad and free ground as not;
3. of the room nothing is filled beyond the window and a cell round it, and every search is lent the same table;
4. the plan is the one that the search in Python finds, which reads no table that is lent;
5. where ten nets fight for the ground of one gap over many rounds, five of them payers: at every search of one, the price it reads lies on the
   history that all the others read, as it is then.

  python3 tests/test_plan_tables_by_window.py          (about 2 s)
"""
import contextlib
import io
import os
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'rust_router', 'tests')]
from test_narrow_places import text                                      # noqa: E402

BAD = []
PRICE = 2.0


def check(what, ok, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        BAD.append(what)


def main():
    import grid_router
    import net_keepouts
    import plan_together as pt
    from kicad_parser import parse_kicad_pcb
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridRouteConfig
    nets = ['A', 'B', 'C', 'W']
    pads = [('A1', 'A', 5, 10, 1.2, 1.2, 0), ('A2', 'A', 15, 10, 1.2, 1.2, 0), ('B1', 'B', 5, 5, 1, 1, 0), ('B2', 'B', 15, 5, 1, 1, 0),
            ('C1', 'C', 80, 10, 1, 1, 0), ('C2', 'C', 90, 10, 1, 1, 0), ('W1', 'W', 10, 13, 1, 1, 0), ('W2', 'W', 60, 3, 1, 1, 0)]
    with tempfile.TemporaryDirectory(prefix='t_window_') as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text(nets, pads, size=(100, 20)))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.25, via_size=0.6, via_drill=0.3, grid_step=0.1,
                          power_net_widths={ids['A']: 1.0, ids['C']: 0.6})
    net_keepouts.attach(pcb, [{'name': 'across the way', 'rule': None, 'polygon': [(9, 2), (11, 2), (11, 18), (9, 18)], 'holes': [], 'layers': {'F.Cu', 'B.Cu'}, 'tracks_allowed': False,
                               'vias_allowed': False, 'nets': frozenset(), 'clearance': 0.0, 'wish': True, 'side': frozenset(['A']), 'dearer': PRICE}])
    asked, real = [], grid_router.plan_search
    dbg = {}

    def seen(*a, **k):
        t = k.get('tight')
        asked.append(dict(nid=a[9], w=a[8], win=a[18], steps=a[4].copy(), first=a[4], theirs=t and t[1].copy(), lent=t and t[1], walls=t and t[0].any()))
        return real(*a, **k)

    def plan(**kw):
        with contextlib.redirect_stdout(io.StringIO()):
            want = [ids[n] for n in 'ABC']
            return pt.plan_routes(pcb, cfg, want, build_base_obstacle_map(pcb, cfg, want), **kw)[0]
    grid_router.plan_search = seen
    try:
        routes = plan(dbg=dbg)
    finally:
        grid_router.plan_search = real
    w, h, i0, j0 = (dbg[k] for k in ('W', 'H', 'I0', 'J0'))
    one = next(q for q in asked if q['nid'] == ids['A'])
    shape = lambda t: t.reshape(-1, h, w)                                                              # noqa: E731
    at = lambda t, x, y: shape(t)[0, round(y / 0.1) - j0, round(x / 0.1) - i0]                         # noqa: E731
    (x0, y0, x1, y1), inside = one['win'], np.zeros((h, w), dtype=bool)
    inside[max(y0 - 1, 0):y1 + 2, max(x0 - 1, 0):x1 + 2] = True
    price = np.zeros((2, h, w))
    for cells, _places, much in net_keepouts.priced(pcb, (ids['A'],), cfg):
        for i, j, layer in np.asarray(cells).reshape(-1, 3).tolist():
            if 0 <= i - i0 < w and 0 <= j - j0 < h:
                price[layer, j - j0, i - i0] = much
    check('1. the price where the ground is dearer, and nowhere else', price[:, inside].max() == PRICE and np.array_equal(shape(one['steps'])[:, inside], price[:, inside]),
          (price[:, inside].max(), np.abs(shape(one['steps'])[:, inside] - price[:, inside]).max()))
    reads = [int(at(one['theirs'], x, y)) for x, y in ((10, 13), (5, 5), (5, 10), (7.5, 8))]
    check("2. the wall and B's pad are dear to A, its own pad and the ground between are not", reads == [-1, -1, ids['A'], 0] and not one['walls'], (reads, ids))
    check('3. nothing beyond its window', not inside.all() and not shape(one['theirs'])[:, ~inside].any(), one['win'])
    wide = [q['lent'] for q in asked if q['theirs'] is not None]
    check('3. one table for the nets of both widths', {q['nid'] for q in asked if q['theirs'] is not None} == {ids['A'], ids['C']} and all(t is wide[0] for t in wide), len(wide))
    check('4. the plan is the one of the search in Python', routes == plan(search='py') and len(routes) == 3, {n: len(routes.get(i, ())) for n, i in ids.items()})

    names, across = [f'N{k}' for k in range(10)], (6, 8, 9, 7, 5, 3, 0, 4, 1, 2)
    pads = [p for k, n in enumerate(names) for p in ((f'L{k}', n, 3, 3 + 1.7 * k, 1, 1, 0), (f'R{k}', n, 37, 3 + 1.7 * across[k], 1, 1, 0))] + [
        ('W1', 'W', 20, 4.5, 2, 9, 0), ('W2', 'W', 20, 15.5, 2, 9, 0)]
    with tempfile.TemporaryDirectory(prefix='t_window_') as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text([*names, 'W'], pads, size=(40, 20)))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.25, via_size=0.6, via_drill=0.3, grid_step=0.1)
    net_keepouts.attach(pcb, [{'name': 'the gap', 'rule': None, 'polygon': [(16, 2), (24, 2), (24, 18), (16, 18)], 'holes': [], 'layers': {'F.Cu', 'B.Cu'}, 'tracks_allowed': False,
                               'vias_allowed': False, 'nets': frozenset(), 'clearance': 0.0, 'wish': True, 'side': frozenset(names[::2]), 'dearer': PRICE}])
    payers, history, first, off, rises = {ids[n] for n in names[::2]}, [], [], [], [0]

    def follow(*a, **k):
        if a[9] not in payers:
            history[:] = a[4:6]                         # (the history's own tables, as they are at any time)
        elif history:
            more = [a[4] - history[0], a[5] - history[1]]
            first[:] = first or more
            off.append(max(np.abs(x - y).max() for x, y in zip(more, first)))
            rises[0] = max(rises[0], history[0].max())
        return real(*a, **k)

    grid_router.plan_search = follow
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            want = [ids[n] for n in names]
            routes = pt.plan_routes(pcb, cfg, want, build_base_obstacle_map(pcb, cfg, want))[0]
    finally:
        grid_router.plan_search = real
    check('5. the price lies on the history as it is at each search', len(off) > 15 and max(off) < 1e-9 and rises[0] >= 2 and first[0].max() == PRICE and len(routes) == 10,
          (len(off), max(off, default=None), rises[0], len(routes)))
    print('\nFAILED: ' + ', '.join(BAD) if BAD else '\nALL PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
