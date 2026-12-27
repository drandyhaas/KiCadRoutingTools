#!/usr/bin/env python3
"""A net whose class is wider than the run's track, in the route step's plan (py_router/plan_together.py: own_width, _held_wide; #2274).

  python3 tests/test_plan_wide_class.py

The plan finds every route at the run's track. A supply was then widened where there is room; a net that is wide by its class
alone, or by the run's --impedance, was drawn at its own width straight away, and stood too near whatever the narrow track
had just passed. The boards are drawn here, two copper layers, net /W (class of 0.3 mm, the run's track 0.13) between two
pads 20 mm apart; route.py is run as a command.

1. A hole without copper beside its straight way: /W keeps the board's distance from the hole (0.19) and its width.
2. A wall of another net's copper across the front, with a gap that lets a track of 0.13 through and none of 0.3: /W crosses
   it on the back, at its width from end to end.
3. The same wall on both layers: there is no other way, so /W is narrower in the gap, and there alone; the run says so.
4. ...under --escalation off, which draws nothing narrower than asked, it has no copper narrower than its class.
5. The gap of 2 in a run with --impedance: the net keeps the width the impedance asks, clear of the wall.
"""
import json
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]
TRACK, CLEAR, WIDE, HOLE = 0.13, 0.1, 0.3, 0.19
STACK = ('(stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "dielectric 1" (type "core") (thickness 0.2) (material "FR4") '
         '(epsilon_r 4.5) (loss_tangent 0.02)) (layer "B.Cu" (type "copper") (thickness 0.035)) (copper_finish "None") (dielectric_constraints no))')


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, y, hole=False, wall=(), gap=0.42):
    """/W from (90, y) to (110, y), /N well off it; `hole`: 3.2 mm at (100, 100), no copper; `wall`: the layers a wall of net /O
    stands on at x = 100, over the whole board but for `gap` round y = 98.1"""
    U = lambda: str(uuid.uuid4())                                        # noqa: E731
    parts = [('A1', 90, y, 0.6, 0.6, '/W', 'F.Cu'), ('A2', 110, y, 0.6, 0.6, '/W', 'F.Cu'),
             ('B1', 85, 112, 0.6, 0.6, '/N', 'F.Cu'), ('B2', 85, 88, 0.6, 0.6, '/N', 'F.Cu')]
    for L in wall:
        for i, (a, b) in enumerate(((85.4, 98.1 - gap / 2), (98.1 + gap / 2, 114.6))):
            parts.append((f'W{L[0]}{i}', 100, (a + b) / 2, 1.6, b - a, '/O', L))
    nid = {'/W': 1, '/N': 2, '/O': 3}
    t = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 0.27)) (paper "A4")\n'
         '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n'
         f'(setup {STACK} (pad_to_mask_clearance 0)) (net 0 "") (net 1 "/W") (net 2 "/N") (net 3 "/O")\n')
    for ref, x, y_, sx, sy, net, L in parts:
        t += (f'(footprint "t:P" (layer "{L}") (uuid "{U()}") (at {x} {y_}) (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (uuid "{U()}"))\n'
              f'  (pad "1" smd rect (at 0 0) (size {sx} {sy:g}) (layers "{L}") (net {nid[net]} "{net}") (uuid "{U()}")))\n')
    if hole:
        t += (f'(footprint "t:H" (layer "F.Cu") (uuid "{U()}") (at 100 100) (property "Reference" "H1" (at 0 -3) (layer "F.SilkS") (uuid "{U()}"))\n'
              f'  (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask") (uuid "{U()}")))\n')
    t += f'(gr_rect (start 80 85) (end 120 115) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "{U()}"))\n)\n'
    with open(path, 'w', encoding='utf-8') as f:
        f.write(t)
    cls = lambda n, w: dict(name=n, track_width=w, clearance=CLEAR, via_diameter=0.45, via_drill=0.2, diff_pair_width=TRACK, diff_pair_gap=TRACK)  # noqa: E731
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': dict(min_clearance=CLEAR, min_track_width=0.1, min_hole_clearance=HOLE, min_hole_to_hole=0.25,
                                                               min_copper_edge_clearance=0.2, min_via_diameter=0.4, min_through_hole_diameter=0.2)}},
                   'net_settings': {'classes': [cls('Default', TRACK), cls('WIDE', WIDE)], 'netclass_patterns': [dict(netclass='WIDE', pattern='/W')]}}, f)


def off(p, a, b):
    """the distance of point p from the segment a-b"""
    d = (b[0] - a[0], b[1] - a[1])
    u = max(0.0, min(1.0, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / ((d[0] ** 2 + d[1] ** 2) or 1.0)))
    return math.hypot(p[0] - a[0] - u * d[0], p[1] - a[1] - u * d[1])


def routed(name, flags=(), **kw):
    """(/W's tracks, its vias, the least it stands off the wall's copper less the clearance or None, the run's design_rules, is it joined)"""
    with tempfile.TemporaryDirectory() as td:
        src, out, js = (os.path.join(td, f) for f in ('in.kicad_pcb', 'out.kicad_pcb', 'j.json'))
        board(src, **kw)
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, out, '--json-out', js, *flags], capture_output=True, text=True, encoding='utf-8')
        if not os.path.exists(out):
            raise SystemExit(f'BROKEN TEST ({name}): route.py wrote no board (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
        p, J = parse_kicad_pcb(out), json.load(open(js, encoding='utf-8'))
    w = next(i for i, n in p.nets.items() if n.name == '/W')
    segs = [s for s in p.segments if s.net_id == w]
    room = None
    for f in p.footprints.values():
        for q in f.pads:
            if p.nets[q.net_id].name != '/O':
                continue
            for s in (s for s in segs if s.layer in q.layers):
                box = [(q.global_x + i * q.size_x / 2, q.global_y + j * q.size_y / 2) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                n = max(2, int(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) / 0.02))
                for k in range(n + 1):
                    x, y = s.start_x + (s.end_x - s.start_x) * k / n, s.start_y + (s.end_y - s.start_y) * k / n
                    inside = box[0][0] < x < box[2][0] and box[0][1] < y < box[2][1]
                    d = -1.0 if inside else min(off((x, y), box[i], box[(i + 1) % 4]) for i in range(4))
                    room = min(9.0 if room is None else room, d - s.width / 2 - CLEAR)
    return segs, [v for v in p.vias if v.net_id == w], room, J.get('design_rules') or {}, '/W' in (J.get('routed_single') or [])


def main():
    mm = lambda segs, wide: sum(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in segs if (s.width > WIDE - 1e-3) == wide)  # noqa: E731
    for y in (98.1, 98.2):
        segs, _v, _r, _d, joined = routed('hole', ('--escalation', 'board'), y=y, hole=True)
        least = min((off((100, 100), (s.start_x, s.start_y), (s.end_x, s.end_y)) - 1.6 - s.width / 2 for s in segs), default=-1)
        check(f'1. y {y}: the hole keeps its {HOLE} mm, /W its width', joined and least > HOLE - 1e-3 and mm(segs, False) == 0, f'{least:.4f} mm off, {mm(segs, False):.1f} mm narrow')
    segs, vias, room, _d, joined = routed('gap', y=98.1, wall=('F.Cu',))
    check('2. a gap too narrow for its width: on the back, at its width', joined and len(vias) == 2 and mm(segs, False) == 0 and (room is None or room > -1e-3),
          f'{len(vias)} vias, {mm(segs, False):.1f} mm narrow, {room}')
    segs, vias, room, rules, joined = routed('gap on both', y=98.1, wall=('F.Cu', 'B.Cu'))
    row = [r for r in rules.get('narrowed') or () if r.get('net_name') == '/W' and r.get('kind') == 'track_width']
    check('3. no other way: narrow in the gap, wide elsewhere, clear of the wall', joined and 1.0 < mm(segs, False) < 6.0 < mm(segs, True) and room > -1e-3,
          f'{mm(segs, False):.1f} mm narrow, {mm(segs, True):.1f} mm wide, {room}')
    check('3. ...as wide there as the gap lets it, and the run says so', len(row) == 1 and row[0]['requested'] == WIDE and TRACK < row[0]['delivered'] < WIDE
          and abs(row[0]['length_mm'] - mm(segs, False)) < 0.05, row or rules)
    segs, _v, room, _d, joined = routed('off', ('--escalation', 'off'), y=98.1, wall=('F.Cu', 'B.Cu'))
    check('4. --escalation off: nothing narrower than its class', not joined and mm(segs, False) == 0, f'joined {joined}, {mm(segs, False):.1f} mm narrow')
    segs, _v, room, _d, joined = routed('impedance', ('--impedance', '60'), y=98.1, wall=('F.Cu',))
    ws = sorted({round(s.width, 4) for s in segs})
    check('5. --impedance: its width from end to end, clear of the wall', joined and len(ws) == 1 and ws[0] > 0.2 and (room is None or room > -1e-3), f'{ws}, {room}')
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed' + (' -- FAILED: ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
