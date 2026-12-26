#!/usr/bin/env python3
"""The whole route's solve and the HOLES ALREADY ON THE BOARD (whole_solve: a lane's change at its own stub's end;
board_rules.standing_holes).

  python3 tests/test_622_solve_via_off_holes.py

A lane whose tooth is a surface stub may change layer right at the stub's end where a via there stands clear. Clear was
read off the copper alone: beside a neighbour's via on the diagonal, 0.566 mm off, where a board keeps two 0.2 mm holes
0.5 mm apart (0.7 centre to centre), the plan's change stood where no via may, and every stage after it had to move it.
On a made board -- lanes from F.Cu to B.Cu, each with one change, vias of another net standing near their ends -- this pins:

1. the change stands by the stub's end where the holes allow it, the tooth's or the berth's: off the hole, and not back
   behind the band in front of the whole face (where so short a lane has no place left);
2. a rule the copper meets already (0.25 mm): the change stands at the stub's end, as with no hole;
3. a lane the holes leave no place on its whole way: the solve has no plan, and NAMES that lane, for its tooth's and its
   berth's fixed layer, not the lane beside it that has room -- what the round's repair and the ends read."""
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RULES = ('clearance=0.09 track=0.1 via_size=0.45 via_drill=0.2 grid=0.025 hole_to_hole={h} edge_clearance=0.3 fan_track=0.1 '
         'lane_pitch=0.3 exit_pitch=0.32 track_floor=0.0 via_floor=0.0 drill_floor=0.0 ring_floor=0.0')
WAY = 1.8                       # a lane's way from its tooth (x = 1) to its berth: longer than one face band, not than two
APART = 0.7                     # two holes under the 0.5 rule


def solved(td, vias, h2h, lanes=1):
    """the solve of `lanes` lanes 2 mm apart, vias of another net at `vias`: ({lane: where its change stands}, or None with
    no plan; what the solve says of the lanes that have none)"""
    path, X, names = os.path.join(td, 'bench.kicad_pcb'), 2.0 + WAY, [f'L{i + 1}' for i in range(lanes)]
    pads = lambda lay: ''.join(f'    (pad "{i + 1}" smd rect (at 0 {2.0 * i}) (size 0.4 0.4) (layers "{lay}") (net {i + 1} "{n}"))\n'
                               for i, n in enumerate(names))                                             # noqa: E731
    edge = ((-6, -8, X + 6, -8), (X + 6, -8, X + 6, 10), (X + 6, 10, -6, 10), (-6, 10, -6, -8))
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) '
                '(1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n'
                + ''.join(f'  (net {i + 1} "{n}")\n' for i, n in enumerate(names)) + f'  (net {lanes + 1} "OTHER")\n'
                + f'  (footprint "S" (layer "F.Cu") (at 0 0)\n    (property "Reference" "S1" (at 0 0) (layer "F.SilkS"))\n{pads("F.Cu")}  )\n'
                + f'  (footprint "D" (layer "B.Cu") (at {X} 0)\n    (property "Reference" "D1" (at 0 0) (layer "B.SilkS"))\n{pads("B.Cu")}  )\n'
                + ''.join(f'  (segment (start 0 {2.0 * i}) (end 1 {2.0 * i}) (width 0.1) (layer "F.Cu") (net {i + 1}))\n'
                          f'  (segment (start {X} {2.0 * i}) (end {X - 1} {2.0 * i}) (width 0.1) (layer "B.Cu") (net {i + 1}))\n'
                          for i in range(lanes))
                + ''.join(f'  (via (at {x} {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net {lanes + 1}))\n' for x, y in vias)
                + ''.join(f'  (gr_line (start {a} {b}) (end {c} {d}) (layer "Edge.Cuts") (width 0.1))\n' for a, b, c, d in edge) + ')\n')
    with open(path[:-len('.kicad_pcb')] + '.plan.json', 'w') as f:
        json.dump({'escape': True, 'ends': {n: [[1.0, 2.0 * i], [X - 1, 2.0 * i]] for i, n in enumerate(names)},
                   'tooth_layer': {n: 'F.Cu' for n in names}, 'dest_layer': {n: 'B.Cu' for n in names},
                   'tooth_dir': {n: [1, 0] for n in names}, 'stub_dir': {n: [-1, 0] for n in names}}, f)
    out = os.path.join(td, 'solve.json')
    for f_ in (out, out[:-len('.json')] + '.crowded.json'):
        if os.path.exists(f_):
            os.remove(f_)
    env = dict(os.environ, BENCH=path, NETS=','.join(names), DEST='D1', AWX_RULES=RULES.format(h=h2h), STAGE_CACHE='0',
               ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', SOLVE_UNPROVED='1', SOLVE_CROWD='1')
    p = subprocess.run([sys.executable, 'whole_solve.py', out], cwd=os.path.join(ROOT, 'awx'), env=env, capture_output=True,
                       text=True)
    if 'ortools' in p.stderr and 'ModuleNotFoundError' in p.stderr:
        print('SKIP: no ortools')
        raise SystemExit(77)
    if p.returncode == 0:
        J = json.load(open(out))
        return {n: [1.0 + u - J['entry'][n] for u in J['changes'][n]] for n in names}, {}
    if '[INFEASIBLE]' not in p.stdout:
        raise SystemExit(f'BROKEN TEST: whole_solve ended {p.returncode}: {(p.stderr or p.stdout)[-600:]}')
    return None, json.load(open(out[:-len('.json')] + '.crowded.json'))


def main():
    fails = []
    with tempfile.TemporaryDirectory() as td:
        berth = 1.0 + WAY
        # (a via 0.5 mm off the other end, by copper alone no place for a change there: only the end under test has one)
        for what, hole, shut, end in (('tooth', (0.6, 0.4), (berth + 0.3, 0.4), 1.0), ('berth', (berth + 0.4, 0.4), (0.7, 0.4), berth)):
            at, _ = solved(td, [hole, shut], 0.5)
            u = at['L1'][0] if at and len(at['L1']) == 1 else None
            off = None if u is None else math.hypot(u - hole[0], hole[1])
            if u is None or off < APART or abs(u - end) > 0.4:
                fails.append(f'1: a hole 0.566 off the {what}: the change at x = {u}, {off} from the hole (0.7 asked), the '
                             f'stub ends at {end}')
        at, _ = solved(td, [(0.6, 0.4), (berth + 0.3, 0.4)], 0.25)
        if not at or abs(at['L1'][0] - 1.0) > 0.1:
            fails.append(f'2: a rule the copper meets: the change at {at}, not at the stub\'s end')
        # (holes 0.6 off all along the first lane's way: its copper asks 0.545)
        at, said = solved(td, [(0.4 + 0.35 * i, -0.6) for i in range(10)], 0.5, lanes=2)
        if at is not None or said.get('crowded') != ['L1'] or sorted(map(tuple, said.get('rules') or [])) != \
                [('L1', 'berthlay'), ('L1', 'toothlay')]:
            fails.append(f'3: a lane with no place for its change: the plan {at}, named {said}')
    for f in fails:
        print(f'  FAIL: {f}')
    if fails:
        return 1
    print('PASS: a lane changes layer at the first place by its stub\'s end where the holes on the board let a via stand; with '
          'none, the solve names it')
    return 0


if __name__ == '__main__':
    sys.exit(main())
