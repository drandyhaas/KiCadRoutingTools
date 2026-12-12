#!/usr/bin/env python3
"""The row filter that composes every keep-out over a board's rule regions
(a rule area's or a courtyard's clearance rule, `area_clearance`) answers a
row by one table read and keeps a span of cells whole where it can.

Every keep-out row a map build stamps goes through `AreaClearance.keep`,
once per side of the composition. It walked the regions and their masks for
every batch, and cut every span of cells near a region into single cells,
on both sides. A build stamps thousands of batches, and a route step's
rescue rebuilds a window map per attempt: on a board with courtyard rules
that walk was two fifths of the route step.

The filter now reads `_classify`'s answer off a table built once per grid
step, side and layer list, and a span is kept or dropped whole when every
cell of it is on one side, or cut into the runs on this side.

Checks (regions built by hand: a tightened one on one layer with a ring
widened over laid copper, and a relaxing one on every layer, overlapping):
  1. every kind of row, on each side: the cells kept are the cells
     `_classify` keeps, row by row -- with the table, and without it
     (`KEPT_TABLE_MAX` 0), where the filter classifies as before;
  2. a span inside a region is one row for that region and no row for the
     outside; a span across its edge is one run on each side, the two
     covering it exactly; a span clear of every region is itself;
  3. a table past `KEPT_TABLE_MAX` entries is not built, and the tables held
     per board are bounded (`KEPT_TABLES`).

    python3 tests/test_dru_region_row_filter.py
"""
import os
import sys
from types import SimpleNamespace

import numpy as np

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import area_clearance as AC  # noqa: E402
from area_clearance import AreaClearance, Region  # noqa: E402
from shapely.geometry import box  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
STEP = 0.1
fails = []


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def area():
    """A relaxing region on every layer (x 2-8, y 2-6) and, later in the
    file, a tightened one on F.Cu (x 6-12, y 4-9) whose ring is widened over
    a piece of laid copper on that layer."""
    loose = Region('lo', 'LO', 0.1, box(2.0, 2.0, 8.0, 6.0), frozenset(LAYERS), 0.0)
    tight = Region('hi', 'HI', 0.5, box(6.0, 4.0, 12.0, 9.0), frozenset(['F.Cu']), 0.8, order=1)
    return AreaClearance([loose, tight], LAYERS, split_reach=0.11,
                         extensions={1: {'F.Cu': box(11.5, 8.0, 15.0, 8.6)}})


def cells(kind, rows):
    """The cells a batch covers, sorted (a span as each of its cells)."""
    a = np.asarray(rows, dtype=np.int64)
    if kind in ('cells', 'vias'):
        out = a.reshape(-1, 3 if kind == 'cells' else 2)
    else:
        w = 4 if kind == 'cell_spans' else 3
        a = a.reshape(-1, w)
        n = np.maximum(a[:, 2] - a[:, 1] + 1, 0)
        st = np.zeros(len(n), dtype=np.int64)
        np.cumsum(n[:-1], out=st[1:])
        cols = [np.repeat(a[:, 0], n),
                np.repeat(a[:, 1], n) + np.arange(int(n.sum())) - np.repeat(st, n)]
        if w == 4:
            cols.append(np.repeat(a[:, 3], n))
        out = np.column_stack(cols)
    return out[np.lexsort(out.T[::-1])] if len(out) else out


def expected(ac, kind, rows, layers, want):
    """The cells of ``rows`` `_classify` keeps, one cell at a time."""
    c = cells(kind, rows)
    if not len(c):
        return c
    lay = c[:, 2].astype(np.int32) if kind in ('cells', 'cell_spans') else None
    return c[ac._classify(STEP, c[:, 0].astype(np.int32), c[:, 1].astype(np.int32),
                          lay, layers, want)]


def batch(rng, kind, n_layers, m):
    gx = rng.integers(-20, 190, m).astype(np.int32)
    gy = rng.integers(-20, 130, m).astype(np.int32)
    cols = [gx, gy]
    if kind.endswith('spans'):
        # short spans, spans across a whole region, and spans with no cell
        cols.append((gy + rng.choice([-1, 0, 2, 25, 90], m)).astype(np.int32))
    if kind in ('cells', 'cell_spans'):
        cols.append(rng.integers(0, n_layers, m).astype(np.int32))
    return np.ascontiguousarray(np.column_stack(cols))


has_table = hasattr(AC, 'KEPT_TABLE_MAX')
ok('0: the filter has an answer table', has_table)
table_max = getattr(AC, 'KEPT_TABLE_MAX', None)

# 1: the cells kept, with the table and without it.
rng = np.random.default_rng(5)
for label, cap in (('with the table', table_max), ('without it', 0)):
    if has_table:
        AC.KEPT_TABLE_MAX = cap
    bad = n = 0
    for layers in (LAYERS, ['F.Cu'], ['In1.Cu', 'B.Cu']):
        ac = area()
        cfg = SimpleNamespace(grid_step=STEP, layers=list(layers))
        for kind in ('cells', 'vias', 'cell_spans', 'via_spans'):
            for _trial in range(8):
                rows = batch(rng, kind, len(layers), int(rng.integers(1, 1500)))
                for want in (None, 0, 1):
                    got = cells(kind, ac.keep(kind, rows, cfg, want))
                    exp = expected(ac, kind, rows, list(layers), want)
                    n += 1
                    if got.shape != exp.shape or not np.array_equal(got, exp):
                        bad += 1
    ok(f'1: {label}, every batch keeps the cells _classify keeps', bad == 0,
       f'{bad} of {n} batches differ')
if has_table:
    AC.KEPT_TABLE_MAX = table_max

# 2: whole spans stay whole. Cells: x 3.0 is inside LO only; rows on F.Cu.
ac = area()
cfg = SimpleNamespace(grid_step=STEP, layers=list(LAYERS))
inside = np.array([[30, 25, 55, 0]], dtype=np.int32)         # y 2.5-5.5, in LO
across = np.array([[30, 5, 45, 0]], dtype=np.int32)          # y 0.5-4.5, over LO's edge
clear = np.array([[170, 5, 120, 0]], dtype=np.int32)         # x 17: no region
got_in = ac.keep('cell_spans', inside, cfg, 0)
got_out = ac.keep('cell_spans', inside, cfg, None)
ok('2a: a span inside a region is one row for it, and none for the outside',
   got_in.tolist() == inside.tolist() and len(got_out) == 0,
   f'{len(got_in)} row(s) for the region, {len(got_out)} outside')
a_in = ac.keep('cell_spans', across, cfg, 0)
a_out = ac.keep('cell_spans', across, cfg, None)
both = cells('cell_spans', np.concatenate([a_in, a_out]))
ok('2b: a span across a region\'s edge is one run on each side, covering it exactly',
   len(a_in) == 1 and len(a_out) == 1 and a_out[0, 2] + 1 == a_in[0, 1]
   and np.array_equal(both, cells('cell_spans', across)),
   f'region {a_in.tolist()} outside {a_out.tolist()}')
ok('2c: a span clear of every region is itself',
   ac.keep('cell_spans', clear, cfg, None).tolist() == clear.tolist()
   and len(ac.keep('cell_spans', clear, cfg, 0)) == 0
   and len(ac.keep('cell_spans', clear, cfg, 1)) == 0)

# 3: the table's bounds.
if has_table:
    ac = area()
    ok('3a: a table is built for a side of the composition',
       ac._kept_table(STEP, LAYERS, None) is not None)
    AC.KEPT_TABLE_MAX = 1000
    try:
        ac = area()
        ok('3b: none past KEPT_TABLE_MAX entries', ac._kept_table(STEP, LAYERS, None) is None)
    finally:
        AC.KEPT_TABLE_MAX = table_max
    ac = area()
    for i in range(AC.KEPT_TABLES + 5):
        ac._kept_table(STEP / (i + 1), LAYERS, None)
    ok('3c: at most KEPT_TABLES tables are held', len(ac._kept_memo) <= AC.KEPT_TABLES,
       f'{len(ac._kept_memo)} held')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
