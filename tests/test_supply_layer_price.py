#!/usr/bin/env python3
"""autoroute's route step runs signals through the inner layer of the supplies at a price (autoroute.route_rungs).

  python3 tests/test_supply_layer_price.py

On a four-layer board the planes step pours ground on one inner layer and the supplies on the other. Kept off both, the
signals had the two faces alone. With the supplies' layer open to them they fill it, and a net left open may need it empty,
for what stands in the net's way to move to: at the narrower sizes, routed where one is open, it is a plane again.

1. analyze: the supplies' layer is named, not the ground's; none on two layers.
2. run_plan with a recording chain whose every pass leaves a net open. The fanouts, the pairs and the pairs routed again keep
   off both layers. The first rung's passes have the supplies' at SUPPLY_LAYER_COST, the ground's forbidden, then at
   PLANE_FALLBACK_COST. The rung at the narrower sizes has both forbidden, then both at PLANE_FALLBACK_COST, and
   starts from the board the first one started on.
3. After a kept bus step: the first rung has the ground's at GROUND_AFTER_BUS_COST in every pass, on a board with no layer
   of supplies too, the supplies' at its own price; the rung after it has both at PLANE_FALLBACK_COST, as every other step.
4. At the narrower sizes the plan is asked both ways, with the supplies' layer shut and with it open: open to both passes there where that
   leaves fewer nets out, a plane where as many or more are, or where the plan cannot be asked, and said. Open is asked first, and alone where
   that leaves out so many more than are open that the pass would end by its plan: then neither pass at these sizes runs, and says why.
   Not asked without such a layer, nor where the sizes are those of the rung before.
5. The best board of both rungs ships: the first rung's where the second closes no net more; no second rung where nothing is
   open after the first; the second runs where the first gave no board. With no layer of supplies alone the first rung has
   both forbidden.
6. A pass that routes every net anew takes the grid that is given for it (first_grid), at every size; the one that goes on from its board the board's own.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                                              # noqa: E402
from test_1522_autoroute_fab_floor import RecordingChain                            # noqa: E402

FAILS = []
FOUR = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class Passes(RecordingChain):
    """...told how many nets each route pass leaves open ({tag: nets}; None: no board; every other pass one fewer than the
    pass before it), and the board each step started on"""

    def __init__(self, leaves=None, plans=None):
        super().__init__()
        self.leaves, self.of, self.inputs, self.plans, self.asked = leaves or {}, {}, {}, plans, []

    def plan_leaves(self, board, args, short=False):
        """PLANS: how many nets the plan leaves out with the supplies' layer (shut, open)"""
        self.asked.append((board, costs(args)))
        return self.plans and dict(nets=['N'], left=['N'] * self.plans[costs(args)[2] > 0])

    def run(self, kind, args, tag, **kw):
        self.inputs[tag] = self.cur
        out, s, m = super().run(kind, args, tag, **kw)
        self.of[out] = tag
        return (None if self.leaves.get(tag, 1) is None else out), s, m

    def grade(self, board):
        n = self.leaves.get(self.of.get(board), 99 - len(self.runs))
        return {'open': n, 'drc': 0, 'open_nets': ['N'] * n}


def costs(args):
    i = args.index('--layer-costs') + 1
    return [float(c) for c in args[i:i + len(FOUR)]]


def main():
    print('1. which layers')
    with contextlib.redirect_stdout(io.StringIO()):
        six = AP.analyze(os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb'), bus_step=False)
        two = AP.analyze(os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb'), bus_step=False)
    ground = {l for n, l in six['planes'] if n in six['grounds']}
    expect(len(six['planes']) == 2 and six['supply_layers'] == [l for _n, l in six['planes'] if l not in ground] != [],
           f"the supply's, not the ground's ({six['planes']}: {six['supply_layers']})")
    expect(two['supply_layers'] == [], f"none on two layers ({two['planes']})")

    a = dict(layers=FOUR, clearance=0.1, track=0.1, via=0.45, drill=0.2, fine_via=0.45, fine_drill=0.2, grounds=['GND'],
             planes=[('GND', 'In1.Cu'), ('V', 'In2.Cu')], plane_nets=['GND', 'V'], power_nets=['GND', 'V'],
             size_rungs=[dict(name='standard', clearance=0.1, track=0.1), dict(name='floor', clearance=0.09, track=0.09)],
             layer_costs=[1.0, -1.0, -1.0, 1.0], supply_layers=['In2.Cu'], grid=0.1, congested=False, n_nets=10,
             pair_nets=['D_P', 'D_N'], globs={n: n for n in ('GND', 'V', 'D_P', 'D_N')}, parts=[('U1', 'bga', 0.8)])

    def run(handoff=None, reroute=(), leaves=None, plans=None, **kw):
        ch = Passes(leaves, plans)
        saved = AP.Chain, AP.bus_step, AP.pair_step_followups
        AP.Chain, AP.bus_step = (lambda *_a, **_k: ch), (lambda *_a, **_k: handoff)
        AP.pair_step_followups = lambda *_a, **_k: ([], list(reroute))
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                _ch, best, _g = AP.run_plan('in', 'out', dict(a, **kw), '.', effort_factor=9.0)
        finally:
            AP.Chain, AP.bus_step, AP.pair_step_followups = saved
        return {tag: costs(args) for kind, tag, args in ch.runs if '--layer-costs' in args}, ch, ch.of.get(best)
    print('2. the steps of a chain')
    got, ch, _best = run(reroute=['D_P'])
    own, plane = AP.SUPPLY_LAYER_COST, AP.PLANE_FALLBACK_COST
    shut, before = [1.0, -1.0, -1.0, 1.0], {t: c for t, c in got.items() if not t.startswith('route')}
    expect({'fanout_U1', 'diffpairs', 'reroute_pairs'} <= set(before) and set(map(tuple, before.values())) == {tuple(shut)},
           f'the fanout, the pairs and the pairs routed again: both layers forbidden ({before})')
    passes = {t: c for t, c in got.items() if t.startswith('route')}
    expect(passes == {'route': [1.0, -1.0, own, 1.0], 'route_p2': [1.0, plane, own, 1.0], 'route_floor': shut, 'route_floor_p2': [1.0, plane, plane, 1.0]}
           and 0 < own < plane, f"the passes with the supplies' layer at its price, then as a plane ({passes})")
    expect(ch.inputs['route_floor'] == ch.inputs['route'] != ch.inputs['route_p2'], f'each rung from the board the step started on ({ch.inputs})')

    print('3. after a kept bus step')
    dear = AP.GROUND_AFTER_BUS_COST
    for why, kw, third in (('a layer of supplies', {}, own), ('ground alone', dict(supply_layers=[]), dear)):
        got, _ch, _best = run(handoff=dict(nets=[], names=[], served=[]), **kw)
        passes = {t: c for t, c in got.items() if t.startswith('route')}
        expect(passes == {**dict.fromkeys(('route', 'route_p2'), [1.0, dear, third, 1.0]),
                          **dict.fromkeys(('route_floor', 'route_floor_p2'), [1.0, plane, plane, 1.0])}
               and got['diffpairs'] == [1.0, plane, plane, 1.0] and dear > plane, f"{why}: {passes}")

    print('4. the narrower sizes by the word of the plan')
    free, dearer = [1.0, -1.0, own, 1.0], [1.0, plane, own, 1.0]
    for why, plans, want, says in (('fewer nets left out with the layer open', (37, 6), (free, dearer), 'open to signals'), ('as many', (6, 6), (shut, [1.0, plane, plane, 1.0]), 'kept for them'),
                                   ('more', (6, 7), (shut, [1.0, plane, plane, 1.0]), 'kept for them'), ('none with it shut', (0, 0), (shut, [1.0, plane, plane, 1.0]), 'kept for them'), ('the plan cannot be asked', None, (shut, [1.0, plane, plane, 1.0]), None)):
        got, ch, _best = run(plans=plans)
        told = [d for d in ch.decisions if d.get('nets_out')]
        expect((got['route_floor'], got['route_floor_p2']) == want and [c for _b, c in ch.asked] == [free, shut][:2 if plans else 1] and {b for b, _c in ch.asked} == {ch.inputs['route_floor']}
               and ([d['tag'] for d in told] == ['route_floor'] and says in told[0]['why'] and told[0]['nets_out'] == (dict(shut=plans[0], open=plans[1]) if plans[0] else dict(shut=0)) if says else not told),
               f"{why}: {got['route_floor']} then {got['route_floor_p2']} (asked {ch.asked}, said {told})")
    over = AP.routing_defaults.PLAN_OVER + AP.routing_defaults.PLAN_SHORT
    for more, runs in ((over, True), (over + 1, False)):
        got, ch, _best = run(leaves={'route': 5, 'route_p2': 4}, plans=(90, 4 + more))
        why = ch.skipped.get('route_floor', '')
        expect(('route_floor' in got) == runs and (runs or 'route_floor_p2' not in got and [c for _b, c in ch.asked] == [free] and f'leaves {4 + more} net(s) out, and 4 are open' in why),
               f"four open, {4 + more} left out with the layer open: {'run' if runs else 'not run'} ({sorted(got)}, {ch.asked}, {why!r})")
    same = [dict(name='standard', clearance=0.1, track=0.1), dict(name='floor', clearance=0.09, track=0.1)]
    for why, kw in (('no layer of supplies alone', dict(supply_layers=[])), ('the sizes of the rung before', dict(size_rungs=same))):
        got, ch, _best = run(plans=(37, 6), **kw)
        expect(got.get('route_floor') == shut and not ch.asked, f"{why}: not asked, and a plane ({got.get('route_floor')}, {ch.asked})")

    print('5. which board ships')
    for why, leaves, ships, runs in (
            ('the second rung closes more', {'route': 1, 'route_p2': 1, 'route_floor': 1, 'route_floor_p2': 0}, 'route_floor_p2', True),
            ('it closes no more', {'route': 1, 'route_p2': 1, 'route_floor': 2, 'route_floor_p2': 1}, 'route', True),
            ('nothing open after the first', {'route': 0}, 'route', False),
            ('the first gives no board', {'route': None, 'route_floor': 0}, 'route_floor', True)):
        got, ch, best = run(leaves=leaves)
        expect(best == ships and ('route_floor' in got) == runs, f'{why}: {ships} ({best}, {sorted(t for t in got if t.startswith("route"))})')
        kept = [(ch.of[b], g['open']) for g, b in ch.starts]
        want = [(t, leaves[t]) for t in ((['route'] if leaves['route'] is not None else []) + ([ships if ships != 'route' else 'route_floor_p2'] if runs else []))]
        expect(kept == want, f"...the best board of each start kept for the supplies' step ({kept})")
    got, _ch, _best = run(supply_layers=[])
    expect(got.get('route') == got.get('route_floor') == shut, f'no layer of supplies alone: both forbidden in both ({got})')

    print('6. the grid of a pass that routes every net anew')
    for first, grid, want in ((0.1, 0.05, (0.1, 0.05)), (None, 0.05, (0.05, 0.05)), (0.1, 0.1, (0.1, 0.1))):
        _got, ch, _best = run(first_grid=first, grid=grid)
        at = {tag: float(args[args.index('--grid-step') + 1]) for kind, tag, args in ch.runs if tag.startswith('route')}
        expect(at == {t: want[t.endswith('_p2')] for t in ('route', 'route_p2', 'route_floor', 'route_floor_p2')}, f'{first} for it on a board of {grid:g} mm: each pass that routes every net anew on {want[0]:g}, the one after it on {want[1]:g} ({at})')
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
