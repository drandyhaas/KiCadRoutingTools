#!/usr/bin/env python3
"""A plan's via and the HOLES ALREADY ON THE BOARD (board_rules.standing_holes): one bar, the polish's and the audit's.

  python3 tests/test_622_via_off_standing_holes.py

A board may keep two drills farther apart than the copper round them does: 0.5 mm between two 0.2 mm holes is 0.7 mm
centre to centre, where two 0.45 mm vias a clearance of 0.09 mm apart stand 0.54. The audit held a plan's via to that, the
stage that places it (whole_polish) to the copper alone: it called such a via clear, nothing moved it, the audit found it
again every round, and the whole route's loop stopped on it. On a made board -- one lane, its via, vias of other nets
standing 0.62 mm off -- this pins:

1. one via beside it: the polish moves the lane's via out to the holes' bar, and the audit has no finding; as given it had;
2. one on each side, where moving off the one is moving onto the other: the polish cannot place it and SAYS SO, a via cut
   for the solve at that change (the solve then puts the change elsewhere on the lane), as it does for a lane's copper;
3. a rule the copper meets already (0.25 mm): no hole is listed, and the via stays where it was;
4. the holes listed: a via, a plated pad with a thin ring (a wide one not), a hole with no copper, a slot along its length."""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
from kicad_parser import parse_kicad_pcb  # noqa: E402

RULES = ('clearance=0.09 track=0.1 via_size=0.45 via_drill=0.2 grid=0.025 hole_to_hole={h} edge_clearance=0.3 fan_track=0.1 '
         'lane_pitch=0.3 exit_pitch=0.32 track_floor=0.0 via_floor=0.0 drill_floor=0.0 ring_floor=0.0')
HEAD = """(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "")
  (net 1 "LANE")
  (net 2 "OTHER")
"""
EDGE = ''.join(f'  (gr_line (start {a} {b}) (end {c} {d}) (layer "Edge.Cuts") (width 0.1))\n' for a, b, c, d in
               ((-5, -8, 15, -8), (15, -8, 15, 8), (15, 8, -5, 8), (-5, 8, -5, -8)))
OFF = 0.62                                     # copper asks 0.545 between two vias, the holes 0.7


def part(ref, layer, x, net=1):
    return (f'  (footprint "P" (layer "{layer}") (at {x} 0)\n    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
            f'    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "{layer}") (net {net} "LANE")))\n')


def polished(td, standing, h2h):
    """the polish of a lane whose via stands at (5, 0) beside vias of another net at `standing`, and the audit of the plan as
    given and as polished: (the via's place, the via cuts, the audit's DIVE findings before, after)"""
    path = os.path.join(td, 'bench.kicad_pcb')
    with open(path, 'w') as f:
        f.write(HEAD + part('S1', 'F.Cu', 0) + part('D1', 'B.Cu', 10)
                + '  (segment (start 0 0) (end 1 0) (width 0.1) (layer "F.Cu") (net 1))\n'
                  '  (segment (start 10 0) (end 9 0) (width 0.1) (layer "B.Cu") (net 1))\n'
                + ''.join(f'  (via (at {x} {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2))\n' for x, y in standing)
                + EDGE + ')\n')
    with open(path[:-len('.kicad_pcb')] + '.plan.json', 'w') as f:
        json.dump({'ends': {'LANE': [[1.0, 0.0], [9.0, 0.0]]}, 'tooth_layer': {'LANE': 'F.Cu'}, 'dest_layer': {'LANE': 'B.Cu'},
                   'tooth_dir': {'LANE': [1, 0]}, 'stub_dir': {'LANE': [-1, 0]}}, f)
    given, out = os.path.join(td, 'given.json'), os.path.join(td, 'out.json')
    pieces = [[1.0, 0.0, 5.0, 0.0, 'F.Cu'], [5.0, 0.0, 9.0, 0.0, 'B.Cu']]
    with open(given, 'w') as f:
        json.dump({'lanes': {'LANE': {'xy': [[1.0, 0.0], [5.0, 0.0], [9.0, 0.0]], 'pieces': pieces}},
                   'vias': [['LANE', 5.0, 0.0]], 'changes': {'LANE': [4.0]}, 'islands': {}, 'island_boxes': {}, 'flips': [],
                   'rules': {'grid': 0.025, 'track': 0.1, 'clear': 0.095, 'lane_min': 0.215}}, f)
    env = dict(os.environ, BENCH=path, NETS='LANE', DEST='D1', AWX_RULES=RULES.format(h=h2h), STAGE_CACHE='0')
    env.pop('ROUTE_LAYERS', None)

    def stage(*argv):
        p = subprocess.run([sys.executable, *argv], cwd=os.path.join(ROOT, 'awx'), env=env, capture_output=True, text=True)
        if p.returncode != 0:
            raise SystemExit(f'BROKEN TEST: {argv[0]} ended {p.returncode}: {(p.stderr or p.stdout)[-600:]}')
        return p.stdout
    dives = lambda plan: [ln for ln in stage('whole_audit.py', plan, 'dives').splitlines() if ln.startswith('DIVE LANE')]
    stage('whole_polish.py', given, out)
    res = json.load(open(out))
    return tuple(res['vias'][0][1:3]), res.get('vcuts') or [], dives(given), dives(out)


def main():
    fails = []
    with tempfile.TemporaryDirectory() as td:
        # 1
        at, cuts, before, after = polished(td, [(5.0, OFF)], 0.5)
        if not before:
            raise SystemExit('BROKEN TEST: the audit passes the via as given, 0.62 of 0.7 from a hole')
        if math.hypot(at[0] - 5.0, at[1] - OFF) < 0.7 or after or cuts:
            fails.append(f'1: beside one via: at {at}, {math.hypot(at[0] - 5.0, at[1] - OFF):.3f} from it, cuts {cuts}, '
                         f'the audit {after}')
        # 2
        at, cuts, before, after = polished(td, [(5.0, OFF), (5.0, -OFF)], 0.5)
        if [(c['lane'], c['u']) for c in cuts] != [('LANE', 4.0)]:
            fails.append(f'2: between two vias: no via cut for the solve ({cuts}), the via at {at}, the audit {after}')
        # 3
        at, cuts, before, after = polished(td, [(5.0, OFF)], 0.25)
        if math.hypot(at[0] - 5.0, at[1]) > 1e-9 or before or after or cuts:
            fails.append(f'3: a rule the copper meets: the via moved to {at}, cuts {cuts}, the audit {before} {after}')
        # 4
        from board_rules import standing_holes
        path = os.path.join(td, 'holes.kicad_pcb')
        pad = lambda n, x, kind, size, drill: (f'    (pad "{n}" {kind} oval (at {x} 0) (size {size}) (drill {drill}) '     # noqa: E731
                                               f'(layers "*.Cu" "*.Mask"){"" if kind.startswith("np") else " (net 2 %sOTHER%s)" % (chr(34), chr(34))})\n')
        with open(path, 'w') as f:
            f.write(HEAD + '  (footprint "H" (layer "F.Cu") (at 0 0)\n    (property "Reference" "J1" (at 0 0) (layer "F.SilkS"))\n'
                    + pad(1, 0, 'thru_hole', '0.9 0.9', '0.8') + pad(2, 3, 'thru_hole', '1.6 1.6', '0.8')
                    + pad(3, 6, 'np_thru_hole', '0.8 0.8', '0.8') + pad(4, 9, 'thru_hole', '2.1 0.9', 'oval 2 0.8') + '  )\n'
                    '  (via (at 0 5) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2))\n' + EDGE + ')\n')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        cfg = NS(via_size=0.45, via_drill=0.2, clearance=0.095, hole_to_hole_clearance=0.5)
        got = {}
        for x, y, d, _net, lab in standing_holes(NS(cfg=cfg, pcb=pcb, base_vias=pcb.vias, net_key=lambda n: n)):
            got.setdefault(lab, []).append((round(x, 3), round(d, 3)))
        slot = got.pop('hole J1.4', [])
        if got != {'via OTHER': [(0.0, 0.7)], 'hole J1.1': [(0.0, 1.0)], 'hole J1.': [(6.0, 1.0)]}:
            fails.append(f'4: the holes listed: {got}')
        if not slot or min(slot)[0] > 8.41 or max(slot)[0] < 9.59 or {d for _x, d in slot} != {1.0}:
            fails.append(f'4: the slot is not read along its length: {slot}')
    for f in fails:
        print(f'  FAIL: {f}')
    if fails:
        return 1
    print('PASS: a plan\'s via is moved off the holes already on the board by the bar the audit holds it to, or cut for the solve')
    return 0


if __name__ == '__main__':
    sys.exit(main())
