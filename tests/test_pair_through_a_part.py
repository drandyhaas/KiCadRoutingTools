#!/usr/bin/env python3
"""A pair that goes on from a part in the middle arrives there from the other side.

A pair with a part between its two ends (an ESD protector, a pair of series
parts) is routed leg by leg, and each leg leaves that part on the side the one
before did not arrive on. Which side that was fell out of the first leg by itself:
arrived on the side that faces the next part, the pair had to go up out of the
part, round it, cross its own first leg and come into the last pads from behind.
Now the first leg is asked for the side away from the next part first, and where P
and N come the wrong way round there, from the other side of its own pads as well.

A board written here, 2 layers: a connector on the left whose pads P and N lie one
above the other, a part to the right with P and N side by side in its lower row,
two drilled pads below it, N left of P.

  python3 tests/test_pair_through_a_part.py
"""
import json
import os
import re
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from kicad_parser import parse_kicad_pcb                                   # noqa: E402
from run_utils import check as run_check, evidence                         # noqa: E402

failures = []


def ok(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f' -- {str(detail)[:400]}' if not cond else ''))
    if not cond:
        failures.append(name)


def part(ref, x, y, pads):
    return (f' (footprint "t:{ref}" (layer "F.Cu") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 0) (layer "F.Fab"))\n'
            + ''.join(f'    (pad "{k}" {kind} (at {dx} {dy}) (size {sx} {sy}) {tail}{net})\n' for k, kind, dx, dy, sx, sy, tail, net in pads) + '  )\n')


def board(path):
    smd, thru = '(layers "F.Cu")', '(drill 1.0) (layers "*.Cu")'
    net = {1: ' (net 1 "/D_P")', 2: ' (net 2 "/D_N")'}
    left = [(2 * i + (s > 0) + 1, 'smd rect', 3.2 * s, -4 + 0.8 * i, 2.0, 0.6, smd, net.get(i - 1, '') if s < 0 else '')
            for i in range(10) for s in (-1, 1)]                             # (P's pad above N's, in the outer column)
    middle = [(i + 1 + 8 * (s < 0), 'smd rect', -2.2 + 0.635 * i, 2.9 * s, 0.4, 1.2, smd, net.get({3: 2, 4: 1}.get(i), '') if s > 0 else '')
              for i in range(8) for s in (-1, 1)]
    last = [(1, 'thru_hole rect', -1.27, 0, 1.7, 1.7, thru, net[2]), (2, 'thru_hole circle', 1.27, 0, 1.7, 1.7, thru, net[1])]
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")\n'
                 ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (setup) (net 0 "") (net 1 "/D_P") (net 2 "/D_N")\n'
                 + part('J1', 40, 40, left) + part('U1', 72, 47, middle) + part('J2', 66, 58, last)
                 + ' (gr_rect (start 25 25) (end 95 75) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts")))\n')
    return path


def main():
    work = tempfile.mkdtemp(prefix='krt_through_')
    try:
        src, dst = board(os.path.join(work, 'in.kicad_pcb')), os.path.join(work, 'out.kicad_pcb')
        r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), src, dst, '--nets', '/D_P', '/D_N',
                       '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.127', '--clearance', '0.127', '--diff-pair-gap', '0.127',
                       '--via-size', '0.5', '--via-drill', '0.3', '--no-gnd-vias'], accept=True)
        evidence(dst, 'the routed board')
        q = json.loads(re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)[-1])['pair_reports'][0]
        pcb = parse_kicad_pcb(dst)
        c = q.get('copper') or {}
        ok('the chain is coupled', q['outcome'] == 'coupled' and (c.get('coupled_share') or 0) > 0.85, (q['outcome'], c.get('coupled_share')))
        ok('with no via: no leg crosses another', not pcb.vias, len(pcb.vias))
        ups = [s for s in pcb.segments if s.net_id in (1, 2) and max(s.start_x, s.end_x) > 63 and max(s.start_y, s.end_y) > 58.9]
        ok('it comes into the last pads from above, not from behind', not ups, len(ups))
        r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_connected.py'), dst, '--nets', '/D_P', '/D_N'], accept=True)
        ok('and joins all three', 'ALL NETS FULLY CONNECTED' in r.stdout, r.stdout[-400:])
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f'FAILED: {len(failures)}' if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
