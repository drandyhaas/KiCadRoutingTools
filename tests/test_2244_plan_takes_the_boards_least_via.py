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

    python3 tests/test_2244_plan_takes_the_boards_least_via.py
"""
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb                            # noqa: E402
from test_plan_every_net import writer                              # noqa: E402

LEAST = {'min_via_diameter': 0.3, 'min_through_hole_diameter': 0.15, 'min_track_width': 0.1,
         'min_clearance': 0.1, 'min_via_annular_width': 0.05}


def least_via(dru='', origin=None, pair=False, **mins):
    """(size, drill) of the least via route.py lays for the ringed pad; `pair`: K and Y share
    the ring, and (0, 0) when one of them gets no via."""
    def smd(ref, net, x, y, s=0.4):
        return (ref, x, y, net, 'F.Cu', s, s)
    ring = [smd(f'H{i}{j}', 'W', 6 + 0.62 * i, 10 + 0.62 * j, 0.5)
            for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
    y = [smd('Y1', 'Y', 3, 18), smd('Y2', 'Y', 6, 18)]
    if pair:
        ring = [smd(f'H{i}{j}', 'W', x, 10 + 0.62 * j) for i, x in enumerate((5.38, 6, 6.5, 7.12))
                for j in (-1, 0, 1) if j or i in (0, 3)]
        y = [smd('Y1', 'Y', 6.5, 10, 0.3), smd('Y2', 'Y', 14, 13)]
    with tempfile.TemporaryDirectory() as d:
        b, o = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'o.kicad_pcb')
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
        subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route.py'), b, o,
                        '--nets', 'K', 'Y', '--track-width', '0.15', '--clearance', '0.15',
                        '--via-size', '0.5', '--via-drill', '0.3', '--grid-step', '0.1',
                        '--escalation', 'board'], capture_output=True, timeout=300, check=True)
        vias = parse_kicad_pcb(o).vias
        if pair and len({v.net_id for v in vias}) < 2:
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
            ('D. hole_clearance rule, two pads in one ring', 0.45, 0.2, dict(
                pair=True, dru='(rule c (constraint hole_clearance (min 0.27mm)))')))
    with ThreadPoolExecutor(3) as pool:
        for (row, size, drill, kw), got in zip(rows, pool.map(lambda r: least_via(**r[3]), rows)):
            check(row, got, got == (size, drill) if not kw else
                  got is None or (got[0] >= size - 1e-9 and got[1] >= drill - 1e-9))
    print('FAIL' if failed else 'ALL PASS')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
