#!/usr/bin/env python3
"""The crowded ends' rows that name ONE via are answered by one move of it, clear of all their points
(awx/whole_route.py: repair_ends).

  python3 tests/test_622_crowded_ends_one_move_per_via.py

A loop that stops at crowded ends has the round's fanout bench repaired where they stand, one lane at a time, each by
its worst row -- another net's via nudged off the point the audit found (ends_nudge --via-at), each move chained on
the bench the last one left. A via standing between two lanes' ends was moved off the first lane's point, and then
off the second lane's: the second move put it back toward the first lane, nearer than it began, and that lane --
laid at its neck before any move -- had no way at all.

On a round made for it -- two lanes' berths 0.8 mm apart, another net's via between them, the audit naming each lane
against that via at its own end -- the repair is run with its tools logged, none run:

1. the fixture is the case: both lanes' worst rows name the one via, each at its own point;
2. the via is nudged ONCE, and that nudge is given both lanes' points;
3. the second lane is answered by that move: no nudge of its own;
4. a via named by one lane alone is nudged for its point alone, as before;
5. each point is given with the layer the lane runs on there.
"""
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.2,
                            source='test'))
import whole_route as wr  # noqa: E402

BAD, NCHK = [], [0]
VIA = (10.57, 5.0)                      # the other net's via, between the two lanes' berths
TIPS = {'LA': (10.54, 5.4), 'LB': (10.54, 4.6), 'LC': (10.54, 2.0)}
VIA_C = (10.57, 1.6)                    # another via, named by one lane alone


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board():
    nets = ['LA', 'LB', 'LC', 'PWR', 'GND']
    num = {nm: i + 1 for i, nm in enumerate(nets)}
    via = lambda xy, nm: (f'  (via (at {xy[0]} {xy[1]}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") '  # noqa: E731
                          f'(net {num[nm]}))')
    stub = lambda nm: (f'  (segment (start {TIPS[nm][0] + 0.8} {TIPS[nm][1]}) (end {TIPS[nm][0]} {TIPS[nm][1]}) '  # noqa: E731
                       f'(width 0.1) (layer "B.Cu") (net {num[nm]}))')
    return '\n'.join([
        '(kicad_pcb (version 20240108) (generator "test")',
        '  (general (thickness 1.6))',
        '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))',
        '  (net 0 "")'] + [f'  (net {i} "{nm}")' for nm, i in num.items()] + [
        via(VIA, 'PWR'), via(VIA_C, 'GND'), stub('LA'), stub('LB'), stub('LC'),
        '  (gr_rect (start 0 0) (end 20 10) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))',
        ')', ''])


with tempfile.TemporaryDirectory() as td:
    d, loopd = os.path.join(td, 'r1'), os.path.join(td, 'r1', 'loop')
    os.makedirs(loopd)
    bench = os.path.join(d, 'fo.kicad_pcb')
    with open(bench, 'w') as fh:
        fh.write(board())
    with open(os.path.join(d, 'fo.plan.json'), 'w') as fh:
        json.dump({'chi': 1, 'ends': {n: [[1.0, t[1]], list(t)] for n, t in TIPS.items()},
                   'tooth_layer': {n: 'B.Cu' for n in TIPS}, 'dest_layer': {n: 'B.Cu' for n in TIPS}}, fh)
    with open(os.path.join(d, 'loop.log'), 'w') as fh:
        fh.write(''.join(f'  STATIC {n} at the berths\n' for n in TIPS))
    with open(os.path.join(loopd, 'hp1.json'), 'w') as fh:
        fh.write('{"hot": []}')
    with open(os.path.join(loopd, 'p1.audit'), 'w') as fh:
        fh.write(f'STATIC LA B +0.138/0.168 via PWR at ({TIPS["LA"][0]:.2f},{TIPS["LA"][1]:.2f})\n'
                 f'STATIC LB B +0.138/0.168 via PWR at ({TIPS["LB"][0]:.2f},{TIPS["LB"][1]:.2f})\n'
                 f'STATIC LC B +0.138/0.168 via GND at ({TIPS["LC"][0]:.2f},{TIPS["LC"][1]:.2f})\n')
    rows = wr.audit_static_rows(os.path.join(loopd, 'p1.audit'))
    check('1. the fixture: two lanes\' rows name the one via, each at its own point; a third lane\'s another via',
          sorted((r[1], r[4][0], r[5]) for r in rows) == [('LA', 'PWR', (10.54, 5.4)), ('LB', 'PWR', (10.54, 4.6)),
                                                          ('LC', 'GND', (10.54, 2.0))], rows)
    calls, said = [], []

    def fake_run(argv, env, log_path=None, err=None, to=None, own_process=False):
        calls.append(list(argv))
        return 3, ''
    wr.run = fake_run
    env = {'BENCH0': bench, 'BENCH': bench}
    try:
        wr.repair_ends(d, loopd, env, list(TIPS), said.append)
    except Exception as exc:  # noqa: BLE001
        raise SystemExit(f'BROKEN TEST: repair_ends did not run on the fixture: {type(exc).__name__}: {exc}')
    nudges = [c for c in calls if c[0] == 'ends_nudge.py']
    if not nudges:
        raise SystemExit(f'BROKEN TEST: repair_ends asked no nudge at all: {said}')
    pts = lambda c: sorted(tuple(round(float(v), 2) for v in p.split(',')[:2]) for p in c[3].split(';'))  # noqa: E731
    at = lambda c: next((a.split('=', 1)[1] for a in c if a.startswith('--via-at=')), None)          # noqa: E731
    on_pwr = [c for c in nudges if at(c) == f'{VIA[0]:.4f},{VIA[1]:.4f}']
    check('2. the via the two lanes name is nudged once, given both lanes\' points',
          len(on_pwr) == 1 and pts(on_pwr[0]) == sorted([TIPS['LB'], TIPS['LA']]),
          [(c[2], c[3], at(c)) for c in nudges])
    check('3. the second lane is answered by that move: no nudge of its own',
          any('LB at the berths' in s and 'answered by the move for LA' in s for s in said), said)
    on_gnd = [c for c in nudges if at(c) == f'{VIA_C[0]:.4f},{VIA_C[1]:.4f}']
    check('4. a via one lane alone names is nudged for its point alone',
          len(on_gnd) == 1 and pts(on_gnd[0]) == [TIPS['LC']], [(c[2], c[3], at(c)) for c in nudges])
    check('5. each point with the layer the lane runs on there', all(p.split(',')[2:] == ['B.Cu'] for c in nudges for p in c[3].split(';')), [c[3] for c in nudges])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
