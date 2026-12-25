#!/usr/bin/env python3
"""A pair is laid the same whatever interpreter adds its lengths up: no choice of the pair step hangs on the last bit of one.

  python3 tests/test_pair_ties.py

The last bit of a length is the interpreter's own -- sum() compensates since Python 3.12, math.hypot rounds better since 3.10 -- and
the plugin runs in KiCad's older one. Two choices of the pair step were ties decided by it, and the command line laid another board
than the plugin did. A pair of more than two terminals is routed as a chain, and a chain and its reverse are as long as each other;
a leg's grid step beside its partner is pulled to the pair's gap where the two face each other for one step, or not.

1. the orders of random and of regular sets of terminals are the same with sum() as either interpreter has it, and with every
   coordinate a last bit off, for small sets (every order looked at) and large ones (nearest neighbours);
2. between a chain and its reverse the one that starts at the terminal named first comes first;
3. the penalty for wrapping round a terminal does not hang on a neighbour that stands exactly on its axis;
4. a piece of a leg that faces its partner for exactly one grid step is pulled to the pair's gap, wherever on the board it lies and
   with its coordinates a last bit off.
"""
import math
import os
import random
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import diff_pair_multipoint as M  # noqa: E402

BAD = []


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def terminal(k, x, y, a):
    p, n = ((x + s * 0.4 * math.cos(a), y + s * 0.4 * math.sin(a)) for s in (1, -1))
    return tuple(SimpleNamespace(global_x=q[0], global_y=q[1], component_ref=f'U{k}', pad_number=str(i)) for i, q in enumerate((p, n)))


def plain(values, start=0):
    """sum() as it was before 3.12"""
    for v in values:
        start = start + v
    return start


def exact(values, start=0):
    return math.fsum([start, *values])


def orders(terminals, adds):
    M.sum = adds
    try:
        return [[t[0].component_ref for t in chain] for chain in M.candidate_terminal_chains(terminals)]
    finally:
        del M.sum


def bit(t):
    """the terminal, every coordinate a last bit up"""
    return tuple(SimpleNamespace(**{**vars(p), 'global_x': math.nextafter(p.global_x, 1e9) if hasattr(math, 'nextafter') else p.global_x * (1 + 2e-16),
                                    'global_y': p.global_y * (1 + 2e-16)}) for p in t)


rng, sets = random.Random(7), []
for n in (3, 4, 5, 6, 9):
    for _ in range(30 if n < 7 else 10):
        sets.append([terminal(k, rng.uniform(0, 200), rng.uniform(0, 150), rng.uniform(0, 3)) for k in range(n)])
grid = [[terminal(k, 25.4 * (k % 3) + 1.27, 17.78 * (k // 3) + 2.54, 0.0 if k % 2 else math.pi / 2) for k in range(n)] for n in (4, 6, 8)]
apart = [i for i, t in enumerate(sets) if len({tuple(map(tuple, orders(t, a))) for a in (plain, exact)}) > 1]
check('1. random sets: the same orders whichever way the lengths are added up', not apart, apart)
apart = [i for i, t in enumerate(sets) if orders(t, plain) != orders([bit(p) for p in t], plain)]
check('1. ...and with every coordinate a last bit off', not apart, apart)
check('1. ...and sets on a grid', all(orders(t, plain) == orders(t, exact) == orders([bit(p) for p in t], exact) for t in grid))
pairs = [(a, b) for t in sets if len(t) < 7 for os_ in (orders(t, plain),) for a, b in zip(os_, os_[1:]) if a == b[::-1]]
check('2. of a chain and its reverse the one that starts at the terminal named first', len(pairs) > 80 and all(a[0] < b[0] for a, b in pairs), len(pairs))
line = [terminal(0, 0.1 + 0.2, 10.0, 0.0), terminal(1, 10.3, 10.0, 0.0), terminal(2, 20.7, 10.0, 0.0)]
check('3. neighbours exactly on a terminal\'s axis cost no wrap', orders(line, plain)[0] == ['U0', 'U1', 'U2'] and orders([bit(t) for t in line], exact)[0] == ['U0', 'U1', 'U2'])

# ---- 4: a leg on the grid 0.4 above its partner, two steps long, the first of them beside the partner's last
from diff_pair_routing import pull_to_pair_gap  # noqa: E402
from kicad_parser import PCBData, BoardInfo, Segment  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
config = GridRouteConfig()
config.track_width, config.clearance, config.diff_pair_gap, config.grid_step, config.layers = 0.15, 0.2, 0.2, 0.1, ['F.Cu', 'B.Cu']
config.coupled_pair_clearances = {frozenset((1, 2)): {**{kind: {'F.Cu': 0.2, 'B.Cu': 0.2} for kind in ('track', 'layer', 'pad')}, 'stack': 0.2}}
empty = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0, 0, 300, 300)), nets={}, footprints={}, vias=[], segments=[], pads_by_net={})


def leg(k, off=0.0):
    """the leg's middle piece's height after the pull, at x = k / 10, its coordinates `off` last bits off"""
    at = lambda x, y: (x * (1 + off * 2.3e-16), y * (1 - off * 2.3e-16))              # noqa: E731
    x, y = k * 0.1, 50.0
    seg = lambda a, b, n: Segment(*at(*a), *at(*b), 0.15, 'F.Cu', n)                # noqa: E731
    partner = [seg((x - 2.0, y), (x + 0.1, y), 2)]
    own = [seg((x - 0.4, y + 0.8), (x, y + 0.4), 1), seg((x, y + 0.4), (x + 0.2, y + 0.4), 1), seg((x + 0.2, y + 0.4), (x + 0.6, y + 0.8), 1)]
    out = pull_to_pair_gap(partner + own, empty, 1, 2, 1, config)
    return tuple(sorted({round(s.start_y, 4) for s in out if s.net_id == 1 and abs(s.start_y - s.end_y) < 1e-6}))


got = {leg(k, off) for k in range(1000, 1400) for off in (-1, 0, 1)}
check('4. one grid step side by side is enough, wherever it lies', len(got) == 1 and min(min(got)) < 50.36, sorted(got)[:4])

print(f'\n{len(BAD)} failed' if BAD else '\nall passed')
sys.exit(1 if BAD else 0)
