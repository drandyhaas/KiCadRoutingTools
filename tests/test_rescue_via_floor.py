#!/usr/bin/env python3
"""The rescue ladder under `--escalation board` reaches the via the board
declares, not the tool's fab-profile floor above it.

`rule_floors` under board returns `rules.floor('via_diameter')`, which the fab
profile raises (design_rules._fab, raise-only, `fab_bound`). Handed to
`escalation_rungs` as extra floors, that lifted every rung onto the fab floor,
so a via the board itself allows (and the board tier ladder offers) was never
tried by a rescue. `net_rescue._rescue_via_floors` hands the ladder the board's
own minimum in that one case:

  1. board, fab floor above the board's via min: the floor is the board's min,
     and the rescue ladder has a rung below the fab floor, none below the board.
  2. board, the board's min above the fab floor: unchanged (the board binds).
  3. fab and off: unchanged (no rung is below the fab floor; off has no ladder).
  4. a .kicad_dru via rule above both binds: the floor is the rule.

    python3 tests/test_rescue_via_floor.py
"""
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import fab_tiers  # noqa: E402
from design_rules import DesignRules, parse_dru  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from net_rescue import _rescue_via_floors  # noqa: E402


def rules(board_via, fab_via, dru=''):
    dr = DesignRules()
    dr.board_min = {'min_via_diameter': board_via, 'min_through_hole_diameter': 0.2,
                    'min_track_width': 0.1}
    dr.classes = {}
    dr.memberships = {1: frozenset({'Default'})}
    dr.net_names = {1: 'A'}
    dr.copper_layers = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    dr.fab_floor = {'via_diameter': fab_via}
    dr.cli = {}
    if dru:
        dr.rules, dr.notes = parse_dru(dru)
    dr._finish()
    return dr


def run(policy, board_via, fab_via, dru=''):
    fab_tiers.set_default_fab_tier('auto')
    fab_tiers.set_escalation_policy(policy, {})
    try:
        cfg = GridRouteConfig(layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'])
        cfg.rules = rules(board_via, fab_via, dru)
        floors = _rescue_via_floors(cfg, 1)
        rungs = fab_tiers.escalation_rungs(4, extra_floors=floors)
        return cfg.rule_floors(1), floors, [round(r['via_diameter'], 3) for r in rungs]
    finally:
        fab_tiers.set_escalation_policy('fab', {})


def main():
    print('1. board: fab floor above the board min')
    plain, floors, vias = run('board', 0.30, 0.45)
    assert plain.get('via_diameter') == 0.45, ('the resolver is fab-raised', plain)
    assert floors['via_diameter'] == 0.30, floors
    assert vias and min(vias) < 0.45 - 1e-9, ('a rung below the fab floor', vias)
    assert min(vias) >= 0.30 - 1e-9, ('no rung below the board', vias)
    assert {k: v for k, v in floors.items() if k != 'via_diameter'} == \
        {k: v for k, v in plain.items() if k != 'via_diameter'}, 'only the via floor moves'
    print(f'   PASS: {vias}')

    print('2. board: the board min binds')
    plain, floors, vias = run('board', 0.50, 0.45)
    assert floors == plain and floors['via_diameter'] == 0.50, floors
    assert all(v >= 0.50 - 1e-9 for v in vias), vias
    print('   PASS')

    print('3. fab and off unchanged')
    plain, floors, vias = run('fab', 0.30, 0.45)
    assert floors == plain, (floors, plain)
    plain, floors, vias = run('off', 0.30, 0.45)
    assert floors == plain and vias == [], (floors, vias)
    print('   PASS')

    print('4. a via rule above both binds')
    dru = '(version 1)\n(rule big (constraint via_diameter (min 0.6mm)))\n'
    plain, floors, vias = run('board', 0.30, 0.45, dru)
    assert floors['via_diameter'] == 0.6, floors
    assert all(v >= 0.6 - 1e-9 for v in vias), vias
    print('   PASS')
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
