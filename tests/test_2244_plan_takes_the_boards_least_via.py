#!/usr/bin/env python3
"""Under `--escalation board` the plan of a run's nets takes the smallest via
the board itself allows, also where the fab profile's floor is above it, and
never one below the board's own minimums or rules (#2244).

One pad is ringed by another net's pads, so only a small via gets it out. Each
row is a route.py run, read off the vias it laid:
  A. the board allows 0.30/0.15: the pad gets out on the ladder's 0.35/0.15
  B. a hole rule on the net, a via rule bound by an area, or a ring minimum
     holds the plan's small via
  C. the minimums an earlier step lowered count as the board first had them
  D. two pads in one ring on a board with a hole_clearance rule: both get out
     (with the via for the plan alone the first one's closed the other in)
  E. the ladder that every step down walks (rescue, taps, layer switches) has it too
  F. a board whose minimum no fab makes, or that has none, gets the finest via of the
     fab profile and no finer: its rungs are only ever raised
  G. by default too the plan's small via keeps a rule of the net's own

    python3 tests/test_2244_plan_takes_the_boards_least_via.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb                            # noqa: E402
from test_plan_every_net import writer                              # noqa: E402

LEAST = {'min_via_diameter': 0.3, 'min_through_hole_diameter': 0.15, 'min_track_width': 0.1,
         'min_clearance': 0.1, 'min_via_annular_width': 0.05}
NO_FAB = {'min_via_diameter': 0.1, 'min_through_hole_diameter': 0.05, 'min_via_annular_width': 0.02,
          'min_hole_clearance': 0.05}


def board(d, dru='', origin=None, pair=False, **mins):
    """the board of a row in the folder `d`, its project and its rules: its path"""
    def smd(ref, net, x, y, s=0.4):
        return (ref, x, y, net, 'F.Cu', s, s)
    ring = [smd(f'H{i}{j}', 'W', 6 + 0.62 * i, 10 + 0.62 * j, 0.5)
            for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
    y = [smd('Y1', 'Y', 3, 18), smd('Y2', 'Y', 6, 18)]
    if pair:
        ring = [smd(f'H{i}{j}', 'W', x, 10 + 0.62 * j) for i, x in enumerate((5.38, 6, 6.5, 7.12))
                for j in (-1, 0, 1) if j or i in (0, 3)]
        y = [smd('Y1', 'Y', 6.5, 10, 0.3), smd('Y2', 'Y', 14, 13)]
    b = os.path.join(d, 'b.kicad_pcb')
    writer()(b, [smd('K1', 'K', 6, 10, 0.3), smd('K2', 'K', 14, 10), *ring, *y], [])
    pro = {'board': {'design_settings': {'rules': {**LEAST, **mins}}},
           'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.15,
                                         'via_diameter': 0.5, 'via_drill': 0.3}]}}
    if origin:
        pro['kicad_routing_tools'] = {'fab_floor_origin': {**LEAST, **origin}}
    with open(b[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump(pro, f)
    with open(b[:-3] + 'dru', 'w', encoding='utf-8') as f:
        f.write('(version 1)\n' + dru)
    return b


def ladders():
    """[{net: (size, drill) of the finest rung its ladder of descents has}]: under `--escalation board` and by default,
    where K has a rule of its own for its hole"""
    import fab_tiers
    from kicad_dru import install_layer_clearances
    from routing_config import GridRouteConfig
    out, kept = [], fab_tiers.get_escalation_policy()
    with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
        b = board(d, dru='(rule h (condition "A.NetName == \'K\'") (constraint hole_size (min 0.2mm)))')
        pcb = parse_kicad_pcb(b)
        for policy in ('board', 'fab'):
            fab_tiers.set_policy_from_args(SimpleNamespace(escalation=policy, clearance=0.15), b)
            config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.15, via_size=0.5, via_drill=0.3)
            install_layer_clearances(config, None, b, pcb)
            out.append({n.name: min((r['via_diameter'], r['via_drill']) for r in fab_tiers.escalation_rungs(
                2, extra_floors=config.rule_floors(i))) for i, n in pcb.nets.items() if n.name in ('K', 'Y')})
        fab_tiers.set_escalation_policy(*kept)
    return out


def least_via(policy='board', **kw):
    """(size, drill) of the least via route.py lays for the ringed pad; `pair`: K and Y share
    the ring, and (0, 0) when one of them gets no via."""
    with tempfile.TemporaryDirectory() as d:
        b, o = board(d, **kw), os.path.join(d, 'o.kicad_pcb')
        subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route.py'), b, o,
                        '--nets', 'K', 'Y', '--track-width', '0.15', '--clearance', '0.15',
                        '--via-size', '0.5', '--via-drill', '0.3', '--grid-step', '0.1',
                        '--escalation', policy], capture_output=True, timeout=300, check=True)
        vias = parse_kicad_pcb(o).vias
        if kw.get('pair') and len({v.net_id for v in vias}) < 2:
            return 0.0, 0.0
        return min(((v.size, v.drill) for v in vias), default=None)


def main():
    failed = []

    def check(row, got, ok):
        print(f"{'PASS' if ok else 'FAIL'}: {row}: least via {got}")
        if not ok:
            failed.append(row)

    rows = (
            ('A. the least via the board allows', 0.35, 0.15, {}),
            ('B. hole rule on the net', 0.3, 0.2, dict(
                dru='(rule h (condition "A.NetName == \'K\'") (constraint hole_size (min 0.2mm)))')),
            ('B. via rule bound by an area', 0.4, 0.15, dict(
                dru='(rule a (condition "A.insideArea(\'X\')") (constraint via_diameter (min 0.4mm)))')),
            ('B. ring minimum', 0.45, 0.15, dict(min_via_annular_width=0.15)),
            ('C. via minimum lowered by a step', 0.4, 0.15, dict(origin={'min_via_diameter': 0.4})),
            ('C. ring minimum lowered by a step', 0.45, 0.15, dict(origin={'min_via_annular_width': 0.15})),
            ('D. hole_clearance rule, two pads in one ring', 0.35, 0.15, dict(
                pair=True, dru='(rule c (constraint hole_clearance (min 0.27mm)))')),
            ('F. a minimum no fab makes', 0.25, 0.15, NO_FAB),
            ('F. no minimum at all', 0.25, 0.15, dict.fromkeys([*LEAST, 'min_hole_clearance'], 0)),
            ('G. by default: hole rule on the net', 0.3, 0.2, dict(
                policy='fab', dru='(rule h (condition "A.NetName == \'K\'") (constraint hole_size (min 0.2mm)))')),
            ('G. by default: via rule on the net', 0.4, 0.15, dict(
                policy='fab', dru='(rule v (condition "A.NetName == \'K\'") (constraint via_diameter (min 0.4mm)))')))
    with ThreadPoolExecutor(3) as pool:
        for (row, size, drill, kw), got in zip(rows, pool.map(lambda r: least_via(**r[3]), rows)):
            check(row, got, got == (size, drill) if not kw else
                  got is None or (got[0] >= size - 1e-9 and got[1] >= drill - 1e-9))
    held, free = ladders()
    check('E. every step down has the via the board allows, and a net with a rule of its own that rule\'s', held,
          held['Y'][0] < 0.45 and held['Y'][1] == 0.15 and held['K'][1] == 0.2)
    check('E. as by default', free, free['Y'][1] <= 0.15 and free['K'][1] == 0.2)
    print('FAIL' if failed else 'ALL PASS')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
