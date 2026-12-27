#!/usr/bin/env python3
"""Another net's track runs out between the two balls of a differential pair, past the array's last pads (awx/one_sides.read_array: go_apart; awx/one_pairs.py).

  python3 tests/test_622_pair_closes_up_at_the_edge.py

The pair's two balls stand in the last column of an array, beside each other. The tracks of other nets come out of the array between them and on either side, from
the balls behind them, and end 0.34 mm past them. Up to there the two legs have no place beside each other, and the search's lattice ends one step further on, at
the line the lanes leave by: along that no step led, so the pair had no way out on its balls' layer -- a via at either end of both its nets, and no way at all where
the other layer is full too. The whole bus step on such a board:

1. the pair is laid on its balls' own layer without a via, the board whole and without a violation;
2. its legs leave their balls straight, and run beside each other as soon as the track between them has ended: within a pitch of its end;
3. every track at 0, 45 or 90 degrees, and the other nets' as they were.
"""
import json
import math
import os
import subprocess
import sys
import tempfile

try:
    import ortools  # noqa: F401  (the group's ends import CP-SAT)
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('awx', 'py_router', 'tests')]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import evidence  # noqa: E402

BAD, NCHK = [], [0]
PITCH, COLS, ROWS = 0.65, 5, 8
U1X, U2X, Y = 10.0, 20.0, 15.0
# {net: the row of its ball in the last column that faces the other part}: the pair, a few lanes; the other nets' balls stand one column in
PAIR = {'B_P': 3, 'B_N': 4}
LANES = {'L0': 0, 'L1': 1, 'L2': 6, 'L3': 7}
OTHERS = {'X1': 2, 'X2': 3, 'X3': 4}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def ball(x, c, r):
    return round(x + (c - (COLS - 1) / 2) * PITCH, 3), round(Y + (r - (ROWS - 1) / 2) * PITCH, 3)


def board(path):
    names = [*PAIR, *LANES, *OTHERS]
    net = lambda n: f'(net {names.index(n) + 1} "{n}")' if n else ''               # noqa: E731

    def part(ref, x, at):
        pads = ''.join(f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (COLS - 1) / 2) * PITCH:.3f} {(r - (ROWS - 1) / 2) * PITCH:.3f}) (size 0.3 0.3) (layers "F.Cu" "F.Mask") {net(at.get((c, r)))})\n'
                       for r in range(ROWS) for c in range(COLS))
        return f'  (footprint "t:BGA" (layer "F.Cu") (at {x} {Y}) (property "Reference" "{ref}" (at 0 -4) (layer "F.SilkS"))\n{pads}  )\n'
    rows = {**PAIR, **LANES}
    tracks = {}
    for n, r in OTHERS.items():
        (x0, y0), (x1, _y) = ball(U1X, COLS - 2, r), ball(U1X, COLS - 1, r)
        tracks[n] = [(x0, y0), (x0 + PITCH / 2, y0 + PITCH / 2), (x1 + 0.34, y0 + PITCH / 2)]
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
                '  (setup (pad_to_mask_clearance 0))\n  (net 0 "")\n' + ''.join(f'  {net(n)}\n' for n in names)
                + part('U1', U1X, {**{(COLS - 1, r): n for n, r in rows.items()}, **{(COLS - 2, r): n for n, r in OTHERS.items()}}) + part('U2', U2X, {(0, r): n for n, r in rows.items()})
                + ''.join(f'  (segment (start {a[0]:.4f} {a[1]:.4f}) (end {b[0]:.4f} {b[1]:.4f}) (width 0.127) (layer "F.Cu") {net(n)})\n' for n, t in tracks.items() for a, b in zip(t, t[1:]))
                + '  (gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')
    with open(path[:-len('pcb')] + 'pro', 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_copper_edge_clearance': 0.2, 'min_hole_to_hole': 0.2}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.127, 'via_diameter': 0.25, 'via_drill': 0.15}]}}, f)
    return tracks['X2'][-1]


with tempfile.TemporaryDirectory() as td:
    inp, out, said = (os.path.join(td, n) for n in ('in.kicad_pcb', 'out.kicad_pcb', 'said.json'))
    tip = board(inp)
    env = {k: v for k, v in os.environ.items() if not k.startswith(('AWX_', 'GROUP_', 'ENDS_', 'BUS_', 'ROUND_', 'ROUTE_'))}
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'), inp, out, '--bus', 'U1:U2', '--inproc', '--clearance', '0.1', '--track-width', '0.127',
                        '--fanout-track-width', '0.1', '--via-size', '0.25', '--via-drill', '0.15', '--json-out', said],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', env={**env, 'KRT_NO_PCBNEW': '1', 'PYTHONDONTWRITEBYTECODE': '1'}, timeout=600)
    if not os.path.isfile(out) or not os.path.getsize(out):
        raise SystemExit(f'BROKEN TEST: the bus step left no board (exit {r.returncode})\n' + (r.stdout + r.stderr)[-2500:])
    pcb = parse_kicad_pcb(evidence(out, 'the routed board'))
    graded = [subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', t), out, *more], capture_output=True, text=True, encoding='utf-8', errors='replace')
              for t, more in (('check_drc.py', ['--clearance', '0.1']), ('check_connected.py', ['--nets', *PAIR, *LANES]))]
    num = {n.name: i for i, n in pcb.nets.items()}
    legs = {n: [s for s in pcb.segments if s.net_id == num[n]] for n in PAIR}
    vias = {n: sum(v.net_id == num[n] for v in pcb.vias) for n in PAIR}
    check('1. the pair laid on its balls\' own layer without a via, the board whole and clean', all(legs.values()) and not any(vias.values()) and {s.layer for q in legs.values() for s in q} == {'F.Cu'}
          and all(q.returncode == 0 for q in graded), (vias, [(q.returncode, q.stdout[-300:]) for q in graded], r.stdout[-600:]))

    def across(net, x):
        """[y] where the net's tracks cross the line x"""
        return [s.start_y + (s.end_y - s.start_y) * (x - s.start_x) / (s.end_x - s.start_x) for s in legs[net] if min(s.start_x, s.end_x) <= x < max(s.start_x, s.end_x)]
    apart = {k: abs(across('B_P', k)[0] - across('B_N', k)[0]) if len(across('B_P', k)) == len(across('B_N', k)) == 1 else math.nan for k in (tip[0] - 0.1, tip[0] + PITCH)}
    check('2. straight out of their balls, one either side of the track between them, and beside each other a pitch past its end', list(apart.values())[0] > 0.6 and list(apart.values())[1] < 0.5, apart)
    odd = [s for s in pcb.segments if min(abs(s.end_x - s.start_x), abs(s.end_y - s.start_y), abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y))) > 2e-3]
    others = {num[n] for n in OTHERS}
    had, has = (sorted((s.net_id, s.start_x, s.start_y, s.end_x, s.end_y) for s in p.segments if s.net_id in others) for p in (parse_kicad_pcb(inp), pcb))
    check('3. every track at 0, 45 or 90 degrees, and the other nets\' as they were', not odd and has == had and had,
          [(s.start_x, s.start_y, s.end_x, s.end_y) for s in odd][:4])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
