#!/usr/bin/env python3
"""Exhausted rescue searches are not run twice on one board
(net_rescue._EXHAUSTED): a rung whose search ran out and kept nothing is
skipped when a later block asks for the same search -- the same net, rung
config, seed rows and fence, and an obstacle map and window board equal
item for item. Anything that differs runs the search again.

Rows:
  1. a boxed pad's gap, asked twice: the second ask runs no search (every
     rung skipped, a 'skipped' line), and returns the same (None, None).
  2. exact only: one foreign track moved 0.05 mm inside the window makes
     the next ask search again; so does a different rung config (track).
  3. exhausted_reset (each top-level batch_route) forgets the board: the
     same ask searches again.
  4. a search that finds a route is never recorded: the open twin board
     routes on both asks.
  5. hostile (coarse) rules: under 0.5 mm track / 0.4 mm clearance the same
     ask is skipped the same way -- the key is the search, never the rules.
  6. the price of lifted routes (_price_lifted, the layer's region cost) is
     part of the search: a map priced differently has another digest.

    python3 tests/test_rescue_exhausted_cache.py
"""
import contextlib
import io
import os
import sys
import tempfile
from dataclasses import replace

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import net_rescue                                               # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402
from routing_config import GridRouteConfig                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402
import pair_exchange  # noqa: E402
pair_exchange.opt_in_reset('board')  # these rows run the opt-in (board) path, #2244

FAILS = []


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def _board(boxed=True, nudge=0.0):
    """One layer. A: pads (10, 10) and (20, 10). With `boxed`, B's ring
    (other net) closes A's left pad all round; `nudge` moves its right side."""
    b = RoutingBoard(w=30, h=20, layers=('F.Cu',))
    b.pad('U1', 10.0, 10.0, 'A')
    b.pad('U2', 20.0, 10.0, 'A')
    b.pad('U3', 8.0, 8.0, 'B')
    if boxed:
        r = 12.0 + nudge
        b.ring([(8.0, 8.0), (r, 8.0), (r, 12.0), (8.0, 12.0)], 'B', w=0.25)
    return b.text()


def _load(text):
    d = tempfile.mkdtemp(prefix='xcache_')
    p = os.path.join(d, 'b.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return parse_kicad_pcb(p)


def _net(pcb, name):
    return next(i for i, n in pcb.nets.items() if n.name == name)


def _ask(pcb, cfg):
    a = _net(pcb, 'A')
    stats = {}
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        res = net_rescue._attempt_edge(pcb, a, (10.0, 10.0, 10.0, 20.0, 10.0),
                                       cfg, None, stats=stats)
    return res, stats.get('searches', 0), buf.getvalue()


def _cfg(track=0.15, clearance=0.15):
    return GridRouteConfig(layers=['F.Cu'], grid_step=0.1, track_width=track,
                           clearance=clearance, via_size=0.6, via_drill=0.3)


def rows(cfg, tag):
    net_rescue.exhausted_reset()
    pcb = _load(_board())
    r1, n1, _ = _ask(pcb, cfg)
    r2, n2, log2 = _ask(pcb, cfg)
    print(f'{tag or "1. "}boxed pad asked twice: {n1} then {n2} search(es)')
    check(r1 == (None, None) and n1 > 0, f'{tag}first ask searches and fails')
    check(n2 == 0 and r2 == (None, None), f'{tag}second ask runs no search, same answer')
    check('the same search ran out before' in log2, f'{tag}a skipped line says why')
    return pcb


def main():
    pcb = rows(_cfg(), '')

    moved = _load(_board(nudge=0.05))
    _r, n, _ = _ask(moved, _cfg())
    print(f'2. a foreign track moved 0.05 mm: {n} search(es)')
    check(n > 0, 'changed window copper searches again')
    _r, n, _ = _ask(pcb, _cfg(track=0.2))
    check(n > 0, 'a different rung config searches again')

    # a lap sub-run turns escalation off; its failure must not stand for
    # the same search once necks and via shrinks are allowed again
    import fab_tiers
    import env_knobs
    _esc, _term = fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION
    net_rescue.exhausted_reset()
    _r, fresh, _ = _ask(pcb, _cfg())
    net_rescue.exhausted_reset()
    fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION = 'off', False
    try:
        _ask(pcb, _cfg())
    finally:
        fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION = _esc, _term
    _r, n, _ = _ask(pcb, _cfg())
    print(f'2b. escalation back on after an off-run failure: {n} search(es),'
          f' fresh {fresh}')
    check(n == fresh,'a failure with escalation off is not reused with it on')

    net_rescue.exhausted_reset()
    _r, n, _ = _ask(pcb, _cfg())
    print(f'3. after exhausted_reset: {n} search(es)')
    check(n > 0, 'reset forgets the board')

    net_rescue.exhausted_reset()
    opened = _load(_board(boxed=False))
    (r1, _c1), n1, _ = _ask(opened, _cfg())
    (r2, _c2), n2, _ = _ask(opened, _cfg())
    print(f'4. open board: {n1} then {n2} search(es)')
    check(r1 is not None and r2 is not None and n2 > 0,
          'a found route is never recorded')

    rows(_cfg(track=0.5, clearance=0.4), '5. hostile: ')

    import numpy as np
    from grid_router import GridObstacleMap
    priced = []
    for cost in (0, 500, 900):
        m = GridObstacleMap(2)
        if cost:
            m.set_layer_region_cost_batch(np.array([[1, 5, 6, cost]], dtype=np.int32))
        priced.append(m.content_digest())
    m = GridObstacleMap(2)
    m.set_layer_region_cost_batch(np.array([[0, 5, 6, 500]], dtype=np.int32))
    priced.append(m.content_digest())
    print('6. the same map with a cell priced 0, 500, 900 and on the other layer')
    check(len(set(priced)) == 4, 'each price and layer has its own digest')

    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAIL(S)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
