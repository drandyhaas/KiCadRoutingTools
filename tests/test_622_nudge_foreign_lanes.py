#!/usr/bin/env python3
"""A plane ball's via that ends_nudge moves to give a crowded end its room (--via-at) must not come to stand on another bus's lane.

Buses that share a field route each on a board of its own, and a bus's lanes are on no file but as it publishes them (joint_lanes). The via is no
bus's own: every bus planned its lanes round it where it stood, so a move is held against the lanes of every one of them, also of a bus the
standing order puts behind this one. The tool runs here as the whole route runs it, on a board of one via:

1. alone, the via steps off the point the shortest way, straight from it;
2. with another bus's LAID lane there it goes another way, clear of that lane;
3. ...with another bus's PLANNED lane there too, though that bus stands behind this one in the order;
4. and with lanes about it on every side it stays where it is (exit 3);
5. a track of its own ending at it is in the lane's way on the lane's layer alone (counted on every layer, a supply via's track across the point refused it every step);
6. a via that stands in a part's pad of its net stays in that pad;
7. a track that follows it runs at 0, 45 and 90 degrees, from the end that stayed to the via's new place."""
import json
import math
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _d in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, _d))
from kicad_parser import parse_kicad_pcb  # noqa: E402

N, BAD = [0], []


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


TRACK, CLEAR, VIA, X, Y = 0.1, 0.1, 0.45, 110.0, 110.0
BOARD = f"""(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")
  (general (thickness 1.6)) (paper "A4")
  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "SUPPLY") (net 2 "MINE") (net 3 "THEIRS")
  (gr_rect (start 100 100) (end 120 120) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") (uuid "e1"))
  (via (at {X} {Y}) (size {VIA}) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1) (uuid "v1"))
)
"""


def moved(td, lanes, laid=True, order='THIS,OTHER', joint=True, more='', on=''):
    """(exit code, where the via stands then) of the tool on the board with another bus's `lanes` [(x0, y0, x1, y1, layer)] published; `more`: what else the board holds, `on`: the finding's layer"""
    jd = os.path.join(td, 'joint')
    os.makedirs(os.path.join(jd, 'lanes'), exist_ok=True)
    with open(os.path.join(jd, 'lanes', 'OTHER.json'), 'w') as f:
        json.dump({'bus': 'OTHER', 'stage': 'plan', 'laid': laid, 'vias': [], 'pieces': [[*q, 'THEIRS', TRACK] for q in lanes]}, f)
    bench, out = os.path.join(td, 'bench.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
    with open(bench, 'w', encoding='utf-8') as f:
        f.write(BOARD.rstrip()[:-1] + more + ')\n')
    with open(os.path.join(td, 'bench.plan.json'), 'w') as f:
        json.dump({'ends': {}, 'tooth_dir': {}, 'tooth_layer': {}}, f)
    if os.path.isfile(out):
        os.remove(out)
    env = {**{k: v for k, v in os.environ.items() if not k.startswith(('JOINT_', 'AWX_'))}, 'BENCH': bench, 'BENCH0': bench,
           'AWX_RULES': f'clearance={CLEAR} track={TRACK} via_size={VIA} via_drill=0.2 fan_track={TRACK}',
           **({'JOINT_DIR': jd, 'JOINT_BUS': 'THIS', 'JOINT_PEERS': 'THIS,OTHER', 'JOINT_ORDER': order, 'JOINT_TURN': '0,0.0,0.0',
               'JOINT_FOREIGN': 'all'} if joint else {})}
    # (the finding: a lane's point 0.05 mm too near on the via's west side)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'ends_nudge.py'), out, 'MINE', f'{X - 0.38},{Y}' + on, f'--via-at={X},{Y}'],
                       env=env, capture_output=True, text=True, timeout=120)
    if r.returncode not in (0, 3) or 'Traceback' in r.stderr:
        raise SystemExit('BROKEN TEST: the tool did not run\n' + (r.stdout + r.stderr)[-1500:])
    if r.returncode == 3 and 'NO nudge' not in r.stdout:
        raise SystemExit('BROKEN TEST: exit 3 for another reason\n' + r.stdout[-1500:])
    v = parse_kicad_pcb(out).vias[0] if r.returncode == 0 else None
    return r.returncode, v and (round(v.x - X, 3), round(v.y - Y, 3))


NEED = VIA / 2 + CLEAR + TRACK / 2
EAST = [(X + 0.4, Y - 5, X + 0.4, Y + 5, 'In1.Cu')]          # clear of the via where it stands, in the way of its step east
with tempfile.TemporaryDirectory() as td:
    rc, alone = moved(td, EAST, joint=False)
    check('1. alone the via steps straight off the point', rc == 0 and alone[0] > 0 and abs(alone[1]) < 1e-6, (rc, alone))
    check('1. ...where that lane would meet it', 0.4 - alone[0] < NEED - 1e-3, alone)
    rc, at = moved(td, EAST)
    check('2. with another bus\'s laid lane there it goes another way, clear of it', rc == 0 and 0.4 - at[0] >= NEED - 1e-3, (rc, at))
    check('2. ...and off the point all the same', rc == 0 and math.hypot(at[0] + 0.38, at[1]) - VIA / 2 >= TRACK / 2 + CLEAR, (rc, at))
    rc, at = moved(td, EAST, laid=False)
    check('3. ...with a lane planned there by a bus that stands behind this one', rc == 0 and 0.4 - at[0] >= NEED - 1e-3, (rc, at))
    ring = [(X + s * 0.4, Y - 5, X + s * 0.4, Y + 5, 'In1.Cu') for s in (1, -1)] + [(X - 5, Y + s * 0.4, X + 5, Y + s * 0.4, 'In2.Cu') for s in (1, -1)]
    rc, at = moved(td, ring)
    check('4. with lanes about it on every side it stays', rc == 3 and at is None, (rc, at))
    own = f'  (segment (start {X} {Y}) (end {X - 2} {Y}) (width {TRACK}) (layer "In2.Cu") (net 1) (uuid "s1"))\n'
    rc, at = moved(td, [], joint=False, more=own, on=',In1.Cu')
    check('5. its own track on another layer than the lane\'s: it steps off the point as alone', rc == 0 and at == alone, (rc, at, alone))
    rc, at = moved(td, [], joint=False, more=own, on=',In2.Cu')
    check('5. ...on the lane\'s own layer the track has to come off the point with it: a longer step', rc == 0 and math.hypot(*at) > 2 * math.hypot(*alone), (rc, at))
    pad = (f'  (footprint "C" (layer "F.Cu") (uuid "f1") (at {X} {Y}) (property "Reference" "C1" (at 0 0 0) (layer "F.SilkS") (uuid "p1"))\n'
           '    (pad "1" smd rect (at -0.28 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "SUPPLY") (uuid "p2")))\n')
    rc, at = moved(td, [], joint=False, more=pad)
    check('6. in a pad of its net it goes no way out of it', rc == 0 and at[0] <= 0.02 and abs(at[1]) <= 0.3 and alone[0] > 0.02, (rc, at, alone))

with tempfile.TemporaryDirectory() as td:
    own = ''.join(f'  (segment (start {X} {Y}) (end {X + dx} {Y + dy}) (width {TRACK}) (layer "{L}") (net 1) (uuid "s{L}"))\n'
                  for dx, dy, L in ((0, 2, 'In2.Cu'), (1.5, 1.5, 'B.Cu')))
    rc, at = moved(td, [], joint=False, more=own, on=',In1.Cu')
    pcb = parse_kicad_pcb(os.path.join(td, 'out.kicad_pcb'))
    d = [(abs(s.end_x - s.start_x), abs(s.end_y - s.start_y)) for s in pcb.segments]
    check('7. its tracks at 0, 45 and 90 degrees', rc == 0 and len(d) > 2 and all(min(x, y) < 1e-6 or abs(x - y) < 1e-6 for x, y in d), (rc, at, d))
    for L, far in (('In2.Cu', (X, Y + 2)), ('B.Cu', (X + 1.5, Y + 1.5))):
        ends = [(round(x, 4), round(y, 4)) for s in pcb.segments if s.layer == L for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        odd = sorted(p for p in set(ends) if ends.count(p) == 1)
        check(f'7. ...from the via to the end that stayed, on {L}', odd == sorted([(round(X + at[0], 4), round(Y + at[1], 4)), far]), (odd, at))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
