#!/usr/bin/env python3
"""The foreign-copper rows near a query come from grid buckets once a copper
state is asked often, and they are the rows the box test over every row picks.

`_seg_foreign_seg_dist` and `pcb_modification._connector_candidates` ask, for
a short track, which of a layer's foreign-copper rows (its segments, then
every via) have a box meeting a window round it. On a board of ~100k rows
the test over every row was half of each query. `_foreign_seg_rows` answers
from `_RowGrid` buckets after `_ROW_GRID_AFTER` queries of one copper state,
testing only the candidates.

Checks:
  1. `_RowGrid.candidates` is a superset of the rows whose box meets the
     window (random boxes with long rows, windows on bucket edges, off the
     grid and covering it), and `_foreign_seg_rows` returns exactly
     np.flatnonzero of the full test, in order, with and without buckets;
  2. on a synthetic board of 9,000 rows, `_seg_foreign_seg_dist` returns the
     same float for 3,000 queries, sampled and exact, bucketed and not, and
     the buckets were used;
  3. route.py writes the same board and summary with the buckets forced on
     from the first query as with them off, and the buckets answered queries.

    python3 tests/test_foreign_seg_rows.py
"""
import json
import os
import random
import re
import subprocess
import sys
import tempfile

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                         # noqa: E402
import single_ended_routing as ser                     # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(f"  {'PASS' if cond else 'FAIL'} {name}" + (f'  [{detail}]' if detail else ''))


def boxes(rng, n):
    lo_x = np.array([rng.uniform(-20, 80) for _ in range(n)])
    lo_y = np.array([rng.uniform(-5, 60) for _ in range(n)])
    # mostly short rows, some long (more buckets than one row may enter),
    # some exactly on a bucket edge
    w = np.array([rng.choice((0.0, 0.3, 1.2, rng.uniform(0, 40))) for _ in range(n)])
    h = np.array([rng.choice((0.0, 0.2, 2.5, rng.uniform(0, 30))) for _ in range(n)])
    edge = np.array([rng.random() < 0.1 for _ in range(n)])
    lo_x = np.where(edge, np.round(lo_x / ser._ROW_GRID_MM) * ser._ROW_GRID_MM, lo_x)
    return lo_x, lo_x + w, lo_y, lo_y + h


def windows(rng, k):
    out = []
    for _ in range(k):
        kind = rng.random()
        x, y = rng.uniform(-30, 90), rng.uniform(-15, 70)
        if kind < 0.1:      # off the grid entirely
            x, y = rng.choice((-200.0, 300.0)), rng.choice((-200.0, 300.0))
        r = rng.choice((0.0, 0.5, 5.0, 12.0)) if kind < 0.95 else 200.0
        if kind < 0.2:      # on a bucket edge
            x = round(x / ser._ROW_GRID_MM) * ser._ROW_GRID_MM
        out.append((x - r, x + r + rng.uniform(0, 3), y - r, y + r + rng.uniform(0, 3)))
    return out


def unit():
    rng = random.Random(7)
    lo_x, hi_x, lo_y, hi_y = boxes(rng, 5000)
    nid = np.array([rng.randrange(1, 60) for _ in range(lo_x.size)], dtype=np.int64)
    grid = ser._RowGrid(lo_x, hi_x, lo_y, hi_y)
    missing = wrong = fallback = 0
    for (a, b, c, d) in windows(rng, 2500):
        full = np.flatnonzero((hi_x >= a) & (lo_x <= b) & (hi_y >= c) & (lo_y <= d))
        cand = grid.candidates(a, b, c, d)
        if cand is None:
            fallback += 1
            continue
        missing += int(np.setdiff1d(full, cand).size)
        wrong += int(not (np.all(np.diff(cand) > 0)))
    check('1. candidates hold every row whose box meets the window', missing == 0,
          f'{missing} missing')
    check('1. candidates come ascending, each once', wrong == 0)
    check('1. a window covering the grid reads every row instead', fallback > 0)

    class _Pcb:
        pass
    for after, label in ((0, 'bucketed'), (10 ** 9, 'every row')):
        pcb = _Pcb()
        pcb._foreign_seg_arr_cache = (None, {('F.Cu', 'bbox'): (lo_x, hi_x, lo_y, hi_y)})
        old = ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS
        ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS = after, 0
        try:
            bad = 0
            for (a, b, c, d) in windows(random.Random(11), 1500):
                net = rng.randrange(1, 60)
                got = ser._foreign_seg_rows(pcb, 'F.Cu', nid, net, a, b, c, d)
                want = np.flatnonzero((hi_x >= a) & (lo_x <= b) & (hi_y >= c)
                                      & (lo_y <= d) & (nid != net))
                bad += int(not np.array_equal(got, want))
        finally:
            ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS = old
        grid_used = pcb._foreign_seg_arr_cache[1][('F.Cu', 'rowgrid')][2] is not None
        check(f'1. _foreign_seg_rows ({label}) = the test over every row, in order',
              bad == 0 and grid_used == (after == 0), f'{bad} differ')


def synthetic():
    from kicad_parser import BoardInfo
    from synth import make_net, make_pcb, make_seg
    rng = random.Random(3)
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'],
                   board_bounds=(0.0, 0.0, 120.0, 90.0))
    nets = {i: make_net(i, f'N{i}') for i in range(1, 80)}
    segs = []
    for _ in range(9000):
        x, y = rng.uniform(0, 120), rng.uniform(0, 90)
        L = rng.choice((0.3, 1.0, 3.0, rng.uniform(0, 60)))
        a = rng.uniform(0, 6.283)
        segs.append(make_seg(x, y, x + L * np.cos(a), y + L * np.sin(a),
                             net_id=rng.randrange(1, 80), width=rng.choice((0.15, 0.25, 0.5)),
                             layer='F.Cu'))
    pcb = make_pcb(nets=nets, segments=segs, pads_by_net={i: [] for i in nets}, board_info=bi)
    queries = []
    for _ in range(3000):
        x, y = rng.uniform(-3, 123), rng.uniform(-3, 93)
        queries.append((rng.randrange(1, 80), x, y, x + rng.uniform(-0.6, 0.6),
                        y + rng.uniform(-0.6, 0.6), rng.random() < 0.5))
    res = {}
    for label, after in (('bucketed', 0), ('every row', 10 ** 9)):
        old = ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS
        ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS = after, 0
        pcb._foreign_seg_arr_cache = None
        try:
            res[label] = [ser._seg_foreign_seg_dist(pcb, q[0], q[1], q[2], q[3], q[4], 'F.Cu',
                                                    base_clearance=0.15, exact=q[5])
                          for q in queries]
        finally:
            ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS = old
        if label == 'bucketed':
            ent = pcb._foreign_seg_arr_cache[1].get(('F.Cu', 'rowgrid'))
            check('2. the buckets answered the queries', ent is not None and ent[2] is not None)
    diff = sum(a != b for a, b in zip(res['bucketed'], res['every row']))
    near = sum(v < 1e9 for v in res['every row'])
    check(f'2. {len(queries)} distances identical bucketed and not', diff == 0 and near > 1000,
          f'{diff} differ, {near} near copper')


WRAP = r'''
import atexit, runpy, sys
sys.path.insert(0, sys.argv[1])
mode, script = sys.argv[2], sys.argv[3]
sys.argv = sys.argv[3:]
import single_ended_routing as ser
if mode == 'on':
    ser._ROW_GRID_AFTER, ser._ROW_GRID_MIN_ROWS = 0, 0
else:
    ser._ROW_GRID_MIN_ROWS = 10 ** 12
count = {'grid': 0}
real = ser._RowGrid.candidates
def cand(self, *a):
    count['grid'] += 1
    return real(self, *a)
ser._RowGrid.candidates = cand
atexit.register(lambda: print('COUNTS', count['grid']))
runpy.run_path(script, run_name='__main__')
'''


def board_text(path):
    return re.sub(r'\((uuid|tstamp) "?[0-9a-fA-F-]+"?\)', '(uuid X)',
                  open(evidence(path), encoding='utf-8').read())


def summary(path):
    d = json.load(open(evidence(path)))
    drop = re.compile(r'(time|seconds|elapsed|_s$)')

    def strip(o):
        if isinstance(o, dict):
            return {k: strip(v) for k, v in o.items() if not drop.search(k)}
        if isinstance(o, list):
            return [strip(v) for v in o]
        return o
    return strip(d)


def route_ab():
    env = dict(os.environ, PYTHONPATH=ROOT, PYTHONIOENCODING='utf-8', KRT_NO_BANNER='1')
    with tempfile.TemporaryDirectory() as td:
        wrap = os.path.join(td, 'wrap.py')
        open(wrap, 'w').write(WRAP)
        out = {}
        for mode in ('on', 'off'):
            o = os.path.join(td, f'{mode}.kicad_pcb')
            j = os.path.join(td, f'{mode}.json')
            r = subprocess.run([sys.executable, '-X', 'utf8', wrap, os.path.join(ROOT, 'py_router'),
                                mode, os.path.join(ROOT, 'py_router', 'route.py'), evidence(BOARD),
                                o, '--nets', '*', '--json-out', j],
                               capture_output=True, text=True, env=env, cwd=ROOT)
            if r.returncode != 0:
                check(f'3. route.py ({mode}) ran', False, (r.stdout + r.stderr)[-800:])
                return
            out[mode] = (board_text(o), summary(j),
                         int(re.findall(r'COUNTS (\d+)', r.stdout)[-1]))
        on, off = out['on'], out['off']
        check('3. the routed board is the same text with the buckets as without',
              on[0] == off[0] and len(on[0]) > 10000)
        check('3. so is the route summary', on[1] == off[1] and bool(on[1]))
        check('3. the buckets answered queries (and none without them)',
              on[2] > 0 and off[2] == 0, f'on {on[2]} off {off[2]}')


def main():
    unit()
    synthetic()
    route_ab()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
