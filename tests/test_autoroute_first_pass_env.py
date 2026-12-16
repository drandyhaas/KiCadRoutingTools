#!/usr/bin/env python3
"""A route step's first pass that keeps the signals off the planes leaves its
open nets to the passes that may cross them, with no per-net rescue of its own;
a narrower size rung's first pass keeps it (py_router/autoroute.py:
FIRST_PASS_ENV, first_pass_env, route_passes).

  python3 tests/test_autoroute_first_pass_env.py

The first pass's rescue and its reconciliation laps tried each net that does
not fit on the layers left to it at fine sizes, 10-60 s a net; the next pass
routes it across a plane. On a 4-layer board whose fast lines keep 1 mm from
its comparator inputs, the first pass's rescue ran 76 min and joined 2 of 130
such nets, and the passes crossing the planes routed all of them in 9 min.
Left out of EVERY size rung's first pass, 5 boards shipped a net more open: where
the rescue is what closes the last nets, the later passes, routing on the first
pass's copper, cannot. The narrower rung runs only while nets stay open, so its
first pass keeps the rescue.

1. first_pass_env: KICAD_NET_RESCUE=0 when a layer is forbidden (a negative
   cost) and the effort factor lets the second pass run (2 or more); none with
   every layer open or at a smaller factor;
2. route_passes: the first size rung's first pass runs with it; every later
   pass, and the narrower rung's first pass, without; with every layer open no
   pass does; in --finish no pass does (there the first pass must rank above
   the input board or the passes end);
3. the plan says so: the route row names the pass without the rescue, the
   narrower rung's row says its first pass has it.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from test_1522_autoroute_fab_floor import OpenChain          # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb')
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
    expect('route' in ch.envs and 'route_floor' in ch.envs and len(ch.envs) > 2,
           f"both rungs ran, with later passes ({list(ch.envs)})")
    expect(ch.envs['route'] == {'KICAD_NET_RESCUE': '0'},
           f"the first rung's first pass runs without the rescue ({ch.envs['route']})")
    rest = {t: e for t, e in ch.envs.items() if t != 'route'}
    expect(not any(rest.values()),
           f"every other pass keeps it, the narrower rung's first pass too ({rest})")
    ch = ladder(['1.0', '1.0', '1.0', '1.0'])
    expect(not any(ch.envs.values()), f"every layer open: no pass drops it ({ch.envs})")
    ch = ladder(['1.0', '-1.0', '-1.0', '1.0'], finish=True)
    expect(ch.envs and not any(ch.envs.values()),
           f"--finish: no pass drops it ({ch.envs})")


def test_plan_rows():
    print("3. the plan")
    with contextlib.redirect_stdout(io.StringIO()):
        a = AP.analyze(BOARD)
    expect(any(c < 0 for c in a['layer_costs']) and len(a['size_rungs']) > 1,
           f"the board keeps signals off its planes and has a narrower rung "
           f"({a['layer_costs']}, {[r['name'] for r in a['size_rungs']]})")
    rows = {s['tag']: s for s in AP.plan_steps(a)['steps']}
    expect('KICAD_NET_RESCUE=0' in rows['route']['why'],
           f"the route row names the pass without the rescue ({rows['route']['why'][-120:]})")
    expect('its first pass with the per-net rescue' in rows['route_floor']['why'],
           f"the narrower rung's row says its first pass has it ({rows['route_floor']['why']})")


def main():
    test_first_pass_env()
    test_route_passes()
    test_plan_rows()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: test_autoroute_first_pass_env")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
