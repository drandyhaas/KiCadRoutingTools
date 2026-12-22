#!/usr/bin/env python3
"""Under `--escalation board`, `rule_floors` is the minimum the BOARD declares,
not the fab-profile floor raised above it; outside a rescue a last-resort via
keeps upstream's fab-raised floor, and a plane tap asks for it first.

The fab profile raises a resolved minimum (design_rules._fab, raise-only,
`fab_bound`). `rule_floors` handed that raised value to every descent site
(rescue rungs, the size ladder, refit/forced/layer-switch/tap/swap vias) as
extra floors for `escalation_rungs`, which lifted every rung back onto the fab
floor: a via, drill or width the board itself allows (and the board tier ladder
offers) was never tried. Under board it now takes the board's own `kicad_min`
where the fab profile raised the value:

  1. board, 4 layers, the real fab floors above the board's via/drill: the
     floors are the board's, and the rescue rungs reach the board's via, none
     below it.
  2. board, 2 layers: the track width floor is the board's, not the fab's.
  3. board, the board's mins above the fab floors: unchanged (the board binds).
  4. fab: no board minimum is a floor (Board Setup stays soft); off unchanged.
  5. a .kicad_dru via rule above both binds; a hole rule binds the drill.
  6. a via (layer ...) rule only one release applies, below the fab floor: its
     KiCad minimum binds under either reading (the strictest kicad-side value).
  6b. a courtyard-scoped via minimum stops the descent at its value, or at the
     fab floor where that is lower; it moves no other size.
  7. a first try outside a rescue keeps the fab-raised floor under board, also
     after a rescue raised; inside one it gets the board's; a board minimum
     above the fab's binds there too; every rescue entry is marked and nests;
     the last-resort via asks as a first try.
  8. a fine-pitch plane tap nothing fits tries every rung at the fab-raised
     floor, then at the board's; one that fits at the first never sees the
     second; in a rescue, and under fab, there is one pass.

    python3 tests/test_rescue_via_floor.py
"""
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import fab_tiers  # noqa: E402
from design_rules import DesignRules, parse_dru  # noqa: E402
import routing_config  # noqa: E402
from routing_config import GridRouteConfig, in_rescue  # noqa: E402

L4 = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
L2 = ['F.Cu', 'B.Cu']


def rules(layers, via, hole, track, dru=''):
    dr = DesignRules()
    dr.board_min = {'min_via_diameter': via, 'min_through_hole_diameter': hole,
                    'min_track_width': track}
    dr.classes = {}
    dr.memberships = {1: frozenset({'Default'})}
    dr.net_names = {1: 'A'}
    dr.copper_layers = list(layers)
    dr.fab_floor = dict(fab_tiers.rule_fab_floors(len(layers)))
    dr.cli = {}
    if dru:
        dr.rules, dr.notes = parse_dru(dru)
    dr._finish()
    return dr


def run(policy, layers, via, hole, track, dru='', layer=None, rescue=False, first=False):
    fab_tiers.set_default_fab_tier('auto')
    fab_tiers.set_escalation_policy(policy, {})
    try:
        cfg = GridRouteConfig(layers=list(layers))
        cfg.rules = rules(layers, via, hole, track, dru)
        floors = (in_rescue(cfg.rule_floors) if rescue else cfg.rule_floors)(1, layer, first)
        rungs = fab_tiers.escalation_rungs(len(layers), extra_floors=floors)
        return floors, rungs, fab_tiers.fab_floors(len(layers))
    finally:
        fab_tiers.set_escalation_policy('fab', {})


def tap_vias(policy, rescue, fits):
    """The via sizes one fine-pitch plane tap tries, in order (runs of equal
    sizes once), with every site refused (``fits`` False) or the first taken."""
    from types import SimpleNamespace as NS
    import plane_pad_tap as ppt
    seen = []

    def try_tap_pad(pad, layer, net, pcb, cfg, radius, via_size, via_drill, *a, **k):
        assert abs(cfg.via_size - via_size) < 1e-9, (cfg.via_size, via_size)
        if not seen or seen[-1] != round(via_size, 3):
            seen.append(round(via_size, 3))
        return ppt.TapResult(success=fits)
    pad = NS(net_id=1, size_x=0.2, size_y=0.2, component_ref='U1', pad_number='1',
             global_x=0.0, global_y=0.0, drill=0, layers=['F.Cu'])
    pcb = NS(board_info=NS(copper_layers=list(L4)))
    stubs = {'try_tap_pad': try_tap_pad, 'note_clearance_used': lambda *a, **k: None,
             '_tap_in_net_keepout': lambda *a: [], '_tap_cuts_barrier': lambda *a: None,
             '_tap_breaks_hole_rule': lambda *a: ''}
    keep = {k: getattr(ppt, k) for k in stubs}
    fab_tiers.set_default_fab_tier('auto')
    fab_tiers.set_escalation_policy(policy, {})
    try:
        for k, v in stubs.items():
            setattr(ppt, k, v)
        cfg = GridRouteConfig(layers=list(L4), via_size=0.6, via_drill=0.3)
        cfg.rules = rules(L4, 0.30, 0.15, 0.10)
        fn = in_rescue(ppt.tap_pad_with_escalation) if rescue else ppt.tap_pad_with_escalation
        fn(pad, 'F.Cu', 1, pcb, cfg, 1.0, 0.6, 0.3, try_default=False, fine_for_all=True)
        return seen
    finally:
        for k, v in keep.items():
            setattr(ppt, k, v)
        fab_tiers.set_escalation_policy('fab', {})


def main():
    print('1. board, 4 layers: the board via and drill, not the fab floors')
    floors, rungs, fab = run('board', L4, 0.30, 0.15, 0.10)
    assert fab['via_diameter'] > 0.30 and fab['via_drill'] > 0.15, ('fixture: fab above board', fab)
    assert floors['via_diameter'] == 0.30 and floors['via_drill'] == 0.15, floors
    vias = [round(r['via_diameter'], 3) for r in rungs]
    drills = [round(r['via_drill'], 3) for r in rungs]
    assert min(vias) == 0.30 and min(drills) == 0.15, ('a rung at the board via', vias, drills)
    print(f'   PASS: {list(zip(vias, drills))}')

    print('2. board, 2 layers: the board track width')
    floors, rungs, fab = run('board', L2, 0.30, 0.15, 0.10, layer='F.Cu')
    assert fab['track_width'] > 0.10, ('fixture: fab above board', fab)
    assert floors['track_width'] == 0.10, floors
    assert min(r['track_width'] for r in rungs) < fab['track_width'] - 1e-9, rungs
    print('   PASS')

    print('3. board: the board minimums bind')
    floors, rungs, fab = run('board', L4, 0.60, 0.35, 0.20)
    assert floors == {'track_width': 0.20, 'via_diameter': 0.60, 'via_drill': 0.35}, floors
    assert all(r['via_diameter'] >= 0.60 - 1e-9 for r in rungs), rungs
    print('   PASS')

    print('4. fab: no Board Setup floor; off: unchanged (fab-raised, no ladder)')
    floors, _r, _f = run('fab', L4, 0.30, 0.15, 0.10)
    assert floors == {}, floors
    floors, rungs, fab = run('off', L4, 0.30, 0.15, 0.10)
    assert floors['via_diameter'] == fab['via_diameter'] and rungs == [], (floors, rungs)
    print('   PASS')

    print('5. rules bind')
    dru = ('(version 1)\n(rule big (constraint via_diameter (min 0.6mm)))\n'
           '(rule drill (constraint hole_size (min 0.25mm)))\n')
    floors, rungs, _f = run('board', L4, 0.30, 0.15, 0.10, dru)
    assert floors['via_diameter'] == 0.6 and floors['via_drill'] == 0.25, floors
    assert all(r['via_diameter'] >= 0.6 - 1e-9 and r['via_drill'] >= 0.25 - 1e-9 for r in rungs), rungs
    print('   PASS')

    print('6. a via (layer ...) rule only one release reads, below the fab floor, binds')
    dru = ('(version 1)\n(rule lay (layer "In1.Cu") (condition "A.Type == \'Via\'")'
           ' (constraint via_diameter (min 0.40mm)))\n')
    floors, rungs, _f = run('board', L4, 0.30, 0.15, 0.10, dru, layer='F.Cu')
    assert abs(floors['via_diameter'] - 0.40) < 1e-9, floors
    assert all(r['via_diameter'] >= 0.40 - 1e-9 for r in rungs), rungs
    print('   PASS')
    print('6b. a courtyard-scoped minimum stops the descent, up to the fab floor')
    for want, have in ((0.40, 0.40), (0.60, None), (0.20, 0.30)):
        dru = f"""(version 1)
        (rule "cy" (condition "A.insideCourtyard('U1')")
            (constraint via_diameter (min {want}mm)))"""
        floors, _r, fab = run('board', L4, 0.30, 0.15, 0.10, dru)
        assert floors['via_diameter'] == (have or fab['via_diameter']), (want, floors)
        assert (floors['via_drill'], floors['track_width']) == (0.15, 0.10), floors
    print('   PASS')
    print('7. a first try outside a rescue: the fab-raised floor')
    floors, rungs, fab = run('board', L4, 0.30, 0.15, 0.10, first=True)
    assert (floors['via_diameter'], floors['via_drill']) == (fab['via_diameter'], fab['via_drill']), (floors, fab)
    assert all(r['via_diameter'] >= fab['via_diameter'] - 1e-9 for r in rungs), rungs
    floors, _r, _f = run('board', L4, 0.60, 0.35, 0.20, first=True)
    assert floors == {'track_width': 0.20, 'via_diameter': 0.60, 'via_drill': 0.35}, floors

    floors, _r, _f = run('board', L4, 0.30, 0.15, 0.10, rescue=True, first=True)
    assert floors == {'track_width': 0.10, 'via_diameter': 0.30, 'via_drill': 0.15}, floors
    with open(os.path.join(REPO, 'py_router', 'single_ended_routing.py'), encoding='utf-8') as fh:
        assert fh.read().count('config.rule_floors(net_id, first_try=True)') == 1

    def boom():
        assert routing_config._RESCUE_DEPTH[0] == 2, routing_config._RESCUE_DEPTH
        raise KeyError('x')
    try:
        in_rescue(in_rescue(boom))()
    except KeyError:
        pass
    assert routing_config._RESCUE_DEPTH[0] == 0, routing_config._RESCUE_DEPTH
    import net_rescue
    for f in (net_rescue.rescue_failed_nets, net_rescue.terminal_geometry_escalation,
              net_rescue._attempt_edge):
        assert hasattr(f, '__wrapped__'), f
    print('   PASS')

    print('8. a plane tap: the fab-raised floor first, then the board minimum')
    fab_via = fab_tiers.fab_floors(4)['via_diameter']
    for policy, rescue, fits, want in (('board', False, False, [fab_via, 0.30]),
                                       ('board', False, True, [fab_via]),
                                       ('board', True, False, [0.30]),
                                       ('fab', False, False, None)):
        vias = tap_vias(policy, rescue, fits)
        if want is None:
            assert len(vias) == 1, (policy, vias)
        else:
            assert vias == want, (policy, rescue, fits, vias)
    print('   PASS')
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
