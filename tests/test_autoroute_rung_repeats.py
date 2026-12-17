#!/usr/bin/env python3
"""autoroute's route step does not run a size rung that would route exactly as
the rung before it (py_router/autoroute.py: rung_repeats, route_passes).

  python3 tests/test_autoroute_rung_repeats.py

The narrower rung differs from the wider one only in its --clearance-ceiling
(same track), and route.py reads the ceiling only as min(class, ceiling). When
every net class the starting project declares, the Default class included, is
already at or under both rungs' clearance, the two runs read the same numbers
and lay the same copper: the narrower rung used to run the whole route step
again for nothing.

1. the predicate, on projects written here: every class at or under the
   narrower clearance repeats; a class above it, a Default class above it, a
   different track width, the board's own rules, and a project with no Default
   class do not;
2. route_passes with nets left open after the wider rung: on a project that
   repeats, the narrower rung's passes do not run, each is skipped with the
   reason, and the wider rung's best board is the chain's board; on a project
   with a class above the narrower clearance the narrower rung runs;
3. a rung runs with what the one before it ran with but its ceiling, or it is
   no repeat: where the wider rung's first pass went without the per-net
   rescue (a forbidden layer, FIRST_PASS_ENV), the narrower rung's first pass
   keeps it, so on a project that repeats the narrower rung runs all the same,
   its first pass with no extra settings.
"""
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from test_1522_autoroute_fab_floor import OpenChain          # noqa: E402

FAILS = []
WIDE = dict(name='standard', clearance=0.1, track=0.1)
NARROW = dict(name='floor', clearance=0.09, track=0.1)


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def board(tmp, name, classes):
    """a board whose sibling project declares CLASSES ({name: clearance})"""
    pcb = os.path.join(tmp, f'{name}.kicad_pcb')
    with open(pcb, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test"))\n')
    pro = {'net_settings': {'classes': [
        {'name': n, 'clearance': c, 'track_width': 0.1} for n, c in classes.items()]}}
    with open(os.path.join(tmp, f'{name}.kicad_pro'), 'w') as f:
        json.dump(pro, f)
    return pcb


def test_predicate(tmp):
    print("1. the predicate")
    at = board(tmp, 'at', {'Default': 0.09, 'Power': 0.09})
    under = board(tmp, 'under', {'Default': 0.08, 'Power': 0.05})
    wide_cls = board(tmp, 'wide_cls', {'Default': 0.09, 'Power': 0.2})
    wide_dflt = board(tmp, 'wide_dflt', {'Default': 0.1})
    no_dflt = board(tmp, 'no_dflt', {'Power': 0.05})
    expect(AP.rung_repeats(at, WIDE, NARROW, {}),
           "every class at the narrower clearance: the rung repeats")
    expect(AP.rung_repeats(under, WIDE, NARROW, {}),
           "every class under it: the rung repeats")
    expect(not AP.rung_repeats(wide_cls, WIDE, NARROW, {}),
           "a class above it (capped at 0.1, then at 0.09): the rung routes anew")
    expect(not AP.rung_repeats(wide_dflt, WIDE, NARROW, {}),
           "a Default class above it (the run's base 0.1, then 0.09): the rung routes anew")
    expect(not AP.rung_repeats(at, WIDE, dict(NARROW, track=0.09), {}),
           "a narrower track: the rung routes anew")
    expect(not AP.rung_repeats(at, WIDE, NARROW, {'board_rules': True}),
           "the board's own rules (no ceiling): the rung routes anew")
    expect(not AP.rung_repeats(no_dflt, WIDE, NARROW, {}),
           "no Default class declared: the rung routes anew")
    return at, wide_cls


def ladder(start):
    a = dict(layers=['F.Cu', 'B.Cu'], clearance=0.1, track=0.1, via=0.45, drill=0.2,
             fine_via=0.25, fine_drill=0.15, size_rungs=[WIDE, NARROW], planes=[],
             plane_nets=[], power_nets=[], layer_costs=[1.0, 1.0], grid=0.05,
             congested=False, n_nets=10, pair_nets=[], globs={}, parts=[])
    ch = OpenChain([5, 4, 3, 2, 2, 2])
    ch.cur = start
    AP.route_passes(ch, a, a['layers'], ['1.0'] * 2, effort_factor=100.0)
    return ch


def test_route_passes(at, wide_cls):
    print("2. route_passes: a repeating rung is not run")
    ch = ladder(at)
    tags = [t for t, _ in ch.inputs]
    expect(tags == ['route', 'route_p2', 'route_p3'],
           f"only the wider rung's passes ran ({tags})")
    floor = [t for t in AP.route_tags({'size_rungs': [WIDE, NARROW]})[1]]
    expect(floor and all('routes as the standard sizes did' in ch.skipped.get(t, '')
                         for t in floor),
           f"each of the narrower rung's passes is skipped with the reason "
           f"({ {t: ch.skipped.get(t) for t in floor} })")
    outs = dict(zip(tags, [f'out{i + 1}' for i in range(len(ch.runs))]))
    expect(ch.cur == outs['route_p3'],
           f"the wider rung's best board is the chain's board ({ch.cur})")
    ch = ladder(wide_cls)
    tags = [t for t, _ in ch.inputs]
    expect('route_floor' in tags and not any('routes as the' in ch.skipped[t]
                                             for t in ch.skipped),
           f"a class above the narrower clearance: the narrower rung runs ({tags})")


class EnvChain(OpenChain):
    """OpenChain that records each pass's extra settings"""

    def __init__(self, open_counts):
        super().__init__(open_counts)
        self.envs = {}

    def run(self, kind, args, tag, **kw):
        self.envs[tag] = kw.get('extra_env')
        return super().run(kind, args, tag, **kw)


def test_first_pass_env(at):
    print("3. a rung whose first pass runs with other settings is no repeat")
    a = dict(layers=['F.Cu', 'B.Cu'], clearance=0.1, track=0.1, via=0.45, drill=0.2,
             fine_via=0.25, fine_drill=0.15, size_rungs=[WIDE, NARROW], planes=[],
             plane_nets=[], power_nets=[], layer_costs=[1.0, -1.0], grid=0.05,
             congested=False, n_nets=10, pair_nets=[], globs={}, parts=[])
    ch = EnvChain([5, 4, 3, 2, 2, 2])
    ch.cur = at
    AP.route_passes(ch, a, a['layers'], ['1.0', '-1.0'], effort_factor=100.0)
    tags = [t for t, _ in ch.inputs]
    expect(ch.envs.get('route') == AP.FIRST_PASS_ENV,
           f"the wider rung's first pass went without the rescue ({ch.envs.get('route')})")
    expect('route_floor' in tags and not any('routes as the' in ch.skipped[t] for t in ch.skipped),
           f"so the narrower rung runs, though every class repeats ({tags})")
    expect(ch.envs.get('route_floor') is None,
           f"its first pass with no extra settings ({ch.envs.get('route_floor')})")


def main():
    with tempfile.TemporaryDirectory() as tmp:
        at, wide_cls = test_predicate(tmp)
        test_route_passes(at, wide_cls)
        test_first_pass_env(at)
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: test_autoroute_rung_repeats")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
