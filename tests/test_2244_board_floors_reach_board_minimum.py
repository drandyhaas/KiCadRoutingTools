#!/usr/bin/env python3
"""Under `--escalation board` a net goes down to the via, drill and track the
board itself allows, and never below (#2244).

`rule_floors` gave a board minimum raised to the fab floor, which lifted every
rung back onto it: the smaller via the board allows was never tried. Rows, each
read off rule_floors, the rescue's rungs and its size ladder:
  A. board minimums below the fab floors: the smallest rung is the board's
  B. board minimums above the fab floors: they bind
  C. .kicad_dru minimums between the two bind; so does a layer-scoped one
  D. a via rule by via type binds; one bound by an area or a courtyard keeps
     the fab floor
  E. fab and off: unchanged
  F. route.py: a net's own hole rule holds the plan's small via

    python3 tests/test_2244_board_floors_reach_board_minimum.py
"""
import json
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import fab_tiers                                                    # noqa: E402
import net_rescue                                                   # noqa: E402
from design_rules import DesignRules, parse_dru                     # noqa: E402
from routing_config import GridRouteConfig                          # noqa: E402


def smallest(policy, layers, via, drill, track, dru='', class_width=None):
    """(via, drill, track) of the smallest rescue rung, the same of the size
    ladder, and rule_floors."""
    fab_tiers.set_default_fab_tier('auto')
    fab_tiers.set_escalation_policy(policy, {})
    try:
        dr = DesignRules()
        dr.board_min = {'min_via_diameter': via, 'min_track_width': track,
                        'min_through_hole_diameter': drill}
        dr.memberships, dr.net_names = {1: frozenset({'Default'})}, {1: 'A'}
        dr.copper_layers = list(layers)
        dr.fab_floor = dict(fab_tiers.rule_fab_floors(len(layers)))
        if dru:
            dr.rules, dr.notes = parse_dru('(version 1)\n' + dru)
        dr._finish()
        cfg = GridRouteConfig(layers=list(layers), track_width=0.4, via_size=0.9,
                              via_drill=0.5)
        cfg.rules = dr
        cfg.netclass_width_floors = {1: class_width} if class_width else {}
        pcb = NS(board_info=NS(copper_layers=list(layers)))
        out = [tuple(round(min(getattr(r, k) for r in rungs), 4)
                     for k in ('via_size', 'via_drill', 'track_width')) if rungs else None
               for rungs in (net_rescue._rescue_rungs(cfg, 0.05, pcb, 1),
                             net_rescue._size_escalation_ladder(cfg, pcb, 1))]
        return out[0], out[1], cfg.rule_floors(1)
    finally:
        fab_tiers.set_escalation_policy('fab', {})


def ringed_pad_drill(dru):
    """The least drill route.py lays for a pad ringed by another net's, where
    only a small via fits, on a board that allows 0.30/0.15 vias."""
    from kicad_parser import parse_kicad_pcb
    from test_plan_every_net import writer

    def smd(ref, net, x, y, s=0.4):
        return (ref, x, y, net, 'F.Cu', s, s)
    ring = [smd(f'H{i}{j}', 'W', 6 + 0.62 * i, 10 + 0.62 * j, 0.5)
            for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
    with tempfile.TemporaryDirectory() as d:
        b, o = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'o.kicad_pcb')
        writer()(b, [smd('K1', 'K', 6, 10, 0.3), smd('K2', 'K', 14, 10), *ring,
                     smd('Y1', 'Y', 3, 18), smd('Y2', 'Y', 6, 18)], [])
        with open(b[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {
                'min_via_diameter': 0.3, 'min_through_hole_diameter': 0.15,
                'min_track_width': 0.1, 'min_clearance': 0.1, 'min_via_annular_width': 0.05}}},
                'net_settings': {'classes': [{
                    'name': 'Default', 'clearance': 0.1, 'track_width': 0.15,
                    'via_diameter': 0.5, 'via_drill': 0.3}]}}, f)
        with open(b[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n' + dru)
        subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route.py'), b, o,
                        '--nets', 'K', 'Y', '--track-width', '0.15', '--clearance', '0.15',
                        '--via-size', '0.5', '--via-drill', '0.3', '--grid-step', '0.1',
                        '--escalation', 'board'], capture_output=True, timeout=300, check=True)
        return min(v.drill for v in parse_kicad_pcb(o).vias)


def main():
    l2, l4 = ['F.Cu', 'B.Cu'], ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    failed = []

    def check(row, got, want):
        print(f"{'PASS' if got == want else 'FAIL'}: {row}: {got}")
        if got != want:
            failed.append(row)

    fab = fab_tiers.fab_floors(4)
    assert fab['via_diameter'] > 0.40 and fab['via_drill'] > 0.15, fab
    small = (0.30, 0.15)
    a = smallest('board', l4, *small, 0.10)
    check('A. rescue via, 4 layers', a[0][:2], small)
    check('A. ladder via, 4 layers', a[1][:2], small)
    check('A. rule_floors', (a[2]['via_diameter'], a[2]['via_drill'], a[2]['track_width']),
          (0.30, 0.15, 0.10))
    # A track goes below the fab floor only for a net class that is narrower.
    a2 = smallest('board', l2, *small, 0.10, class_width=0.08)
    check('A. track of a narrower class, 2 layers', (a2[0][2], a2[1][2]), (0.10, 0.10))

    b = smallest('board', l4, 0.60, 0.35, 0.20)
    check('B. board minimums above the fab floors', b[:2], ((0.60, 0.35, 0.20),) * 2)

    c = smallest('board', l4, *small, 0.10,
                 '(rule v (constraint via_diameter (min 0.4mm)))\n'
                 '(rule h (constraint hole_size (min 0.18mm)))\n'
                 '(rule t (constraint track_width (min 0.15mm)))')
    check('C. rule minimums', c[:2], ((0.40, 0.18, 0.15),) * 2)
    c = smallest('board', l4, *small, 0.10,
                 '(rule l (layer "In1.Cu") (condition "A.Type == \'Via\'")'
                 ' (constraint via_diameter (min 0.4mm)))')
    check('C. layer-scoped via rule', (c[0][0], c[1][0]), (0.40, 0.40))

    for cond, want in (("A.insideCourtyard('U1')", fab['via_diameter']),
                       ("A.insideArea('X')", fab['via_diameter']),
                       ("A.Via_Type == 'Through'", 0.40)):
        d = smallest('board', l4, *small, 0.10,
                     f'(rule y (condition "{cond}") (constraint via_diameter (min 0.4mm)))')
        check(f'D. {cond}', (d[0][0], d[1][0]), (want,) * 2)

    check('E. fab: no Board Setup floor', smallest('fab', l4, 0.60, 0.35, 0.20)[2], {})
    check('E. off: nothing shrinks', smallest('off', l4, *small, 0.10)[:2],
          ((0.90, 0.50, 0.40), None))
    drills = [ringed_pad_drill(r) for r in ('', '(rule h (condition "A.NetName == \'K\'")'
                                            ' (constraint hole_size (min 0.2mm)))')]
    check('F. a small via in the ring; under the hole rule none below it',
          (drills[0], drills[1] >= 0.2), (0.15, True))
    print('FAIL' if failed else 'ALL PASS')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
