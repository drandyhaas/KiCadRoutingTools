#!/usr/bin/env python3
"""A route step's first pass that keeps the signals off the planes leaves its
open nets to the passes that may cross them, with no per-net rescue of its own
(py_router/autoroute.py: FIRST_PASS_ENV, first_pass_env, route_passes).

  python3 tests/test_autoroute_first_pass_env.py

The first pass's rescue and its reconciliation laps tried each net that does
not fit on the layers left to it at fine sizes, 10-60 s a net; the next pass
routes it across a plane. On a 4-layer board whose fast lines keep 1 mm from
its comparator inputs, the first pass's rescue ran 76 min and joined 2 of 130
such nets, and the passes crossing the planes routed all of them in 9 min.

1. first_pass_env: KICAD_NET_RESCUE=0 when a layer is forbidden (a negative
   cost) and the effort factor lets the second pass run (2 or more); none with
   every layer open or at a smaller factor;
2. route_passes: the first pass of every size rung runs with it, every later
   pass without; with every layer open no pass does; in --finish no pass does
   (there the first pass must rank above the input board or the passes end).
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from test_1522_autoroute_fab_floor import OpenChain          # noqa: E402

FAILS = []
RUNGS = [dict(name='standard', clearance=0.1, track=0.1),
         dict(name='floor', clearance=0.09, track=0.09)]


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class EnvChain(OpenChain):
    """OpenChain that records each pass's extra settings"""

    def __init__(self, open_counts):
        super().__init__(open_counts)
        self.envs = {}

    def run(self, kind, args, tag, **kw):
        self.envs[tag] = kw.get('extra_env')
        return super().run(kind, args, tag, **kw)


def test_first_pass_env():
    print("1. first_pass_env")
    want = {'KICAD_NET_RESCUE': '0'}
    expect(AP.FIRST_PASS_ENV == want, f"FIRST_PASS_ENV is {AP.FIRST_PASS_ENV}")
    expect(AP.first_pass_env(['1.0', '-1.0', '-1.0', '1.0'], 2.0) == want,
           "a forbidden layer at effort factor 2: no rescue in the first pass")
    expect(AP.first_pass_env(['1.0', '1.0'], 2.0) is None,
           "every layer open: the first pass keeps its rescue")
    expect(AP.first_pass_env(['1.0', '-1.0'], 1.5) is None,
           "a factor under 2 may never run the second pass: the first keeps its rescue")
    got = AP.first_pass_env(['1.0', '-1.0'], 2.0)
    got['KICAD_NET_RESCUE'] = 'changed'
    expect(AP.FIRST_PASS_ENV == want, "each call returns a copy")


def ladder(costs, finish=False):
    a = dict(layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], clearance=0.1, track=0.1,
             via=0.45, drill=0.2, fine_via=0.25, fine_drill=0.15, size_rungs=RUNGS,
             planes=[], plane_nets=[], power_nets=[], layer_costs=[float(c) for c in costs],
             grid=0.05, congested=False, n_nets=10, pair_nets=[], globs={}, parts=[])
    # open after every pass, each better than the last: both rungs run all passes
    ch = EnvChain([9, 8, 7, 6, 5, 4, 3, 2, 1, 1])
    ch.cur = 'start'
    AP.route_passes(ch, a, a['layers'], costs, effort_factor=100.0, finish=finish)
    return ch


def test_route_passes():
    print("2. route_passes")
    ch = ladder(['1.0', '-1.0', '-1.0', '1.0'])
    firsts = [t for t in ch.envs if t in ('route', 'route_floor')]
    later = [t for t in ch.envs if t not in firsts]
    expect(firsts == ['route', 'route_floor'] and later,
           f"both rungs ran, with later passes ({list(ch.envs)})")
    expect(all(ch.envs[t] == {'KICAD_NET_RESCUE': '0'} for t in firsts),
           f"each rung's first pass runs without the rescue ({ {t: ch.envs[t] for t in firsts} })")
    expect(all(not ch.envs[t] for t in later),
           f"every later pass keeps it ({ {t: ch.envs[t] for t in later} })")
    ch = ladder(['1.0', '1.0', '1.0', '1.0'])
    expect(not any(ch.envs.values()), f"every layer open: no pass drops it ({ch.envs})")
    ch = ladder(['1.0', '-1.0', '-1.0', '1.0'], finish=True)
    expect(ch.envs and not any(ch.envs.values()),
           f"--finish: no pass drops it ({ch.envs})")


def main():
    test_first_pass_env()
    test_route_passes()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: test_autoroute_first_pass_env")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
