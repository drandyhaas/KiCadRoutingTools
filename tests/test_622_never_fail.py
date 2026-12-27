#!/usr/bin/env python3
"""The whole route never ends with nothing: the pieces that rank a round's result and lay what there is.

  python3 tests/test_622_never_fail.py

whole_route.chain lays what it can -- a plan the loop held when it did
not pass, an unproved solve's plan, a partial plan when the round laid nothing --
and returns the best: the fewest open nets, then the fewest vias. route_bus then hands on the nets laid connected and puts
the open ones back as they came. This pins the parts that read and write what
those decisions rest on, without a bench to route:

1. count_open: check_connected's log read as the nets open -- unrouted (no copper)
   and in pieces both count;
2. route_bus.open_nets: the same log read as the open nets' names (short, the
   bench's '/DDR3 16x1/SDQ15' read as SDQ15);
3. held_plan: a loop's snapped plan when it has one; nothing when it held none; and its best round's plan snapped,
   and laid (plan_bench), on THAT round's bench -- not the first round's, whose via ends another solve relayed;
   loop_seeds: a stopped loop's best round's solve and flips, and every cut and history it held, for the loop run
   again on a repaired bench;
4. partial_drops: the last resort's sets of lanes left out, each larger -- the named, then to a quarter, then to half
   by name -- and never every lane; core_next: a refused set's next, one lane more -- the one its rules core
   names most, a lane its crowd diagnosis named first, then by name -- and none where the core names no lane not
   already out or the file is missing;
5. route_bus.drc_nets: the nets check_drc's log names in its violations -- both sides of a line between two items
   (a kind prefix, a pad's ref, a [SHORT], a measurement stripped), a net's own line -- and none from before the
   violations or from the warnings after them: the nets route_bus puts back rather than refuse the whole bus.
"""
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import whole_route as wr  # noqa: E402
import route_bus as rb  # noqa: E402

DRC_LOG = """Checking 9 nets matching: ['*SDQ15']
  /DDR3 16x1/SDQ1 (a line before the violations)
============================================================
FOUND 4 DRC VIOLATIONS:

SEGMENT-SEGMENT violations (1):
----------------------------------------
  Seg:/DDR3 16x1/SDQ15 <-> Seg:/DDR3 16x1/SA4 [SHORT]
    Layer: F.Cu, at (120.0, 64.0)
VIA-PAD violations (1):
----------------------------------------
  Pad:/DDR3 16x1/SCKP (U1.A1) <-> Via:GND
SEGMENT-ENDPOINT-GAP violations (1):
----------------------------------------
  /DDR3 16x1/SBA1 (same-net soft joint)
    Layer: F.Cu, endpoint gap: 0.080mm (cap overlap only 0.018mm)
    Ends: (91.200,-48.500) <-> (91.154,-48.434)
  /DDR3 16x1/SDQ2 <-> /DDR3 16x1/SDQ3: dist=0.1000mm, required=0.150mm, violation=0.0500mm

LISTING: 4 of 4 violation(s) shown

WARNINGS (1, not DRC failures):
  /DDR3 16x1/SDQ9 same-net self-crossing: 1
"""

LOG = """Checking 6 nets matching: ['*SDQ15', '*SA4']

============================================================
FOUND 3 ISSUES:

  Unrouted nets (1):
    /DDR3 16x1/SA4 (2 pads)

  Connectivity issues (2):

  /DDR3 16x1/SCKP (net 12):
    Segments: 4, Vias: 1, Pads: 2
    Disconnected components: 2
    Disconnected pads:
      (120.10, 64.00) on F.Cu [U1]
  /DDR3 16x1/SCKN (net 13):
    Segments: 4, Vias: 1, Pads: 2
    Disconnected components: 2
============================================================
"""


def main():
    print('=' * 60)
    print('never fail: ranking and laying a round')
    print('=' * 60)
    fails = []
    with tempfile.TemporaryDirectory() as td:
        cl = os.path.join(td, 'conn.log')
        open(cl, 'w').write(LOG)
        n = wr.count_open(cl)
        if n != 3:
            fails.append(f'count_open: {n}, want 3 (1 unrouted + 2 in pieces)')
        dl = os.path.join(td, 'drc.log')
        open(dl, 'w').write(DRC_LOG)
        got = rb.drc_nets(dl)
        if got != {'SDQ15', 'SA4', 'SCKP', 'GND', 'SBA1', 'SDQ2', 'SDQ3'}:
            fails.append(f'drc_nets: {sorted(got)}, want GND SA4 SBA1 SCKP SDQ15 SDQ2 SDQ3')
        names = rb.open_nets(cl)
        if names != {'SA4', 'SCKP', 'SCKN'}:
            fails.append(f'open_nets: {sorted(names)}, want SA4 SCKN SCKP')
        loopd = os.path.join(td, 'loop')
        os.makedirs(loopd)
        if wr.held_plan(loopd, dict(os.environ)) is not None:
            fails.append('held_plan: a loop that held nothing gave a plan')
        open(os.path.join(loopd, 'plan.json'), 'w').write('{}')
        hp = wr.held_plan(loopd, dict(os.environ))
        if hp != os.path.join(loopd, 'plan.json'):
            fails.append(f'held_plan: {hp}, want the loop\'s snapped plan.json')
        # ...and a loop with no snapped plan whose best round is not its first: that round's plan snapped and laid on
        # THAT round's bench (the snaps stubbed: each records the bench it was run on and leaves its output)
        loopd2 = os.path.join(td, 'loop2')
        os.makedirs(loopd2)
        for nm_ in ('p1.json', 'p2.json'):
            open(os.path.join(loopd2, nm_), 'w').write('{}')
        json.dump({'i': 2, 'score': 1}, open(os.path.join(loopd2, 'best.json'), 'w'))
        json.dump({'1': '/b/fo_layers.kicad_pcb', '2': '/b/bench2.kicad_pcb'},
                  open(os.path.join(loopd2, 'benches.json'), 'w'))
        seen, run0 = [], wr.run

        def run_(argv, env, log_path=None, **kw):
            seen.append((os.path.basename(argv[0]), os.path.basename(argv[1]), env.get('BENCH')))
            open(argv[2], 'w').write('{}')
            return 0, ''
        wr.run = run_
        try:
            hp2 = wr.held_plan(loopd2, dict(os.environ, BENCH='/b/fo_layers.kicad_pcb'))
        finally:
            wr.run = run0
        on = sorted({b_ for _s, _p, b_ in seen})
        if not seen or seen[0][1] != 'p2.json' or on != ['/b/bench2.kicad_pcb']:
            fails.append(f'held_plan: round 2 held, its snaps {seen} -- want p2.json, every one on bench2')
        pb = wr.plan_bench(loopd2, hp2, '/b/fo_layers.kicad_pcb')
        if pb != '/b/bench2.kicad_pcb':
            fails.append(f'plan_bench: the held plan laid on {pb}, want its round\'s bench2')
        # the loop run again on a repaired bench starts at the stopped loop's best round, every cut it held
        json.dump({'rounds': {'1': {'solve': '/r/solve.json', 'flips': ''},
                              '2': {'solve': '/r/loop/s2.json', 'flips': '/r/loop/p1.json'}},
                   'cuts': '/r/loop/dc1.json,/r/loop/c2.json', 'hist': '/r/loop/h1.json'},
                  open(os.path.join(loopd2, 'state.json'), 'w'))
        sv_, seeds_ = wr.loop_seeds(loopd2)
        if sv_ != '/r/loop/s2.json' or seeds_ != {'SEED_CUTS': '/r/loop/dc1.json,/r/loop/c2.json',
                                                  'SEED_FLIPS': '/r/loop/p1.json', 'SEED_HIST': '/r/loop/h1.json'}:
            fails.append(f'loop_seeds: {sv_} {seeds_} -- want round 2\'s solve and flips, every cut and history')
        # the last resort's drop sets
        lanes = [f'L{i}' for i in range(10)]
        got = wr.partial_drops(['L7'], lanes)
        if got != [['L7'], ['L7', 'L0', 'L1'], ['L7', 'L0', 'L1', 'L2', 'L3']]:
            fails.append(f'partial_drops (named L7): {got}')
        got = wr.partial_drops([], lanes)
        if got != [['L0', 'L1', 'L2'], ['L0', 'L1', 'L2', 'L3', 'L4']]:
            fails.append(f'partial_drops (none named): {got}')
        got = wr.partial_drops(['L0', 'L1'], ['L0', 'L1'])
        if got != [['L0']]:
            fails.append(f'partial_drops (two lanes, both named): {got} -- never every lane')
        # ...and a refused set's next, from its own rules core
        cj = os.path.join(td, 'solve.crowded.json')
        legs = {f'L{i}': (f'L{i}',) for i in range(10)}
        json.dump({'crowded': [], 'rules': [['L3', 'vban'], ['L3', 'vsep'], ['L5', 'tips'], ['L5', 'vban'],
                                            ['L5', 'vsep'], ['L7', 'vban'], ['LX', 'vban'], ['LX', 'vsep'],
                                            ['LX', 'tips'], ['LX', 'layers']]}, open(cj, 'w'))
        got = wr.core_next(cj, ['L7'], legs)
        if got != ['L7', 'L5']:
            fails.append(f'core_next (L5 named most, L7 already out, LX no lane): {got}')
        got = wr.core_next(cj, ['L5'], legs)
        if got != ['L5', 'L3']:
            fails.append(f'core_next (L5 out: L3 next): {got}')
        json.dump({'crowded': ['L7'], 'rules': [['L3', 'vban'], ['L3', 'vsep'], ['L7', 'vban']]}, open(cj, 'w'))
        got = wr.core_next(cj, [], legs)
        if got != ['L7']:
            fails.append(f'core_next (the crowded lane first): {got}')
        json.dump({'crowded': ['L2'], 'rules': [['L3', 'vban']]}, open(cj, 'w'))
        got = wr.core_next(cj, ['L3'], legs)
        if got != ['L3', 'L2']:
            fails.append(f'core_next (a crowded lane the rules do not name): {got}')
        json.dump({'crowded': [], 'rules': [['L3', 'vban'], ['LX', 'vsep']]}, open(cj, 'w'))
        got = wr.core_next(cj, ['L3'], legs)
        if got is not None:
            fails.append(f'core_next (no lane named not already out): {got}, want None')
        got = wr.core_next(os.path.join(td, 'none.crowded.json'), ['L3'], legs)
        if got is not None:
            fails.append(f'core_next (no file): {got}, want None')
    for f in fails:
        print(f'  FAIL: {f}')
    if fails:
        return 1
    print('PASS: open nets counted and named, the held plan found, the last resort\'s drop sets, the nets a violation names')
    return 0


if __name__ == '__main__':
    sys.exit(main())
