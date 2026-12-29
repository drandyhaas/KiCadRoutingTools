#!/usr/bin/env python3
"""What follows when a pair is laid is the same wherever it is laid.

The main loop did it at four places and the reroute loop at four, each written
out by hand, and they had drifted apart: only the first try and the first
reroute noted that a swap of polarity was refused, so a pair refused it after a
rip-up or on a fallback layer was missing from the run's summary
(`polarity_swap_denied_pairs`); one forgot to let the pair be queued again.
`diff_pair_loop.take_in_pair` does it for all eight.

  1. a refused swap is noted, the pair may be queued again, its copper stands on
     the board and its nets are routed;
  2. every success line of the two loops is followed by it, and neither loop
     takes a pair in by hand.

    python3 tests/test_pair_taken_in_once.py
"""
import ast
import contextlib
import io
import os
import sys
from types import SimpleNamespace

TESTS = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(TESTS), 'py_router')
sys.path[:0] = [SRC, TESTS]
from diff_pair_loop import take_in_pair                          # noqa: E402
from kicad_parser import Net, Segment                            # noqa: E402
from routing_config import DiffPairNet, GridRouteConfig          # noqa: E402
from synth import make_pad, make_pcb                             # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f' -- {detail}' if not ok else ''))
    if not ok:
        FAILS.append(name)


def main():
    print('1. what it does')
    config = GridRouteConfig()
    config.layers = ['F.Cu', 'B.Cu']
    pair = DiffPairNet(base_name='D', p_net_id=1, n_net_id=2, p_net_name='D_P', n_net_name='D_N')
    pads = {n: [make_pad(net_id=n, x=x, y=y, ref=f'U{x}', num=str(n), net_name=f'D_{n}', size_x=0.2, size_y=0.2, shape='rect',
                         layers=('F.Cu',)) for x in (0, 5)] for n, y in ((1, 0), (2, 0.3))}
    pcb = make_pcb(nets={1: Net(1, 'D_P'), 2: Net(2, 'D_N')}, pads_by_net=pads)
    state = SimpleNamespace(
        pcb_data=pcb, results=[], pad_swaps=[], polarity_swapped_pairs=set(), polarity_swap_denied_pairs=set(),
        remaining_net_ids=[1, 2, 3], routed_net_ids=[], routed_net_paths={}, routed_results={}, diff_pair_by_net_id={},
        track_proximity_cache={}, layer_map={'F.Cu': 0, 'B.Cu': 1}, working_obstacles=None, net_obstacles_cache=None,
        queued_net_ids={1, 3})
    copper = [Segment(start_x=0, start_y=y, end_x=5, end_y=y, width=0.1, layer='F.Cu', net_id=n) for n, y in ((1, 0), (2, 0.3))]
    result = {'new_segments': copper, 'new_vias': [], 'iterations': 1, 'polarity_swap_denied': True}
    cells = {(1, 0.1): 'old', (3, 0.1): 'other'}
    with contextlib.redirect_stdout(io.StringIO()):
        take_in_pair(state, pair, 'D', result, config, cells)
    check('a refused swap of polarity is noted', state.polarity_swap_denied_pairs == {'D'}, state.polarity_swap_denied_pairs)
    check('the pair may be queued again, and no other net is let go', state.queued_net_ids == {3}, state.queued_net_ids)
    check('its copper is on the board', sorted(s.net_id for s in pcb.segments) == [1, 2], [(s.net_id, s.start_x) for s in pcb.segments])
    check('its nets are routed', (state.remaining_net_ids, state.routed_net_ids, set(state.routed_results), state.results)
          == ([3], [1, 2], {1, 2}, [result]), (state.remaining_net_ids, state.routed_net_ids))
    check('what was read of it before is forgotten', set(cells) == {(3, 0.1)}, cells)

    print('2. who does it')
    by_hand = {'apply_polarity_swap', 'record_diff_pair_success', 'record_pair_paths'}
    for path, name, want in (('diff_pair_loop.py', 'route_diff_pairs', 4), ('reroute_loop.py', 'run_reroute_loop', 4)):
        with open(os.path.join(SRC, path), encoding='utf-8') as f:
            loop = next(n for n in ast.parse(f.read()).body if isinstance(n, ast.FunctionDef) and n.name == name)
        called = [n.func.id for n in ast.walk(loop) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)]
        check(f'{name}: at each of its {want} places', called.count('take_in_pair') == want, called.count('take_in_pair'))
        check(f'{name}: and not by hand', not by_hand & set(called), by_hand & set(called))
    print(f"\n{'FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
