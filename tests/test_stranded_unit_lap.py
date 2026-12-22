#!/usr/bin/env python3
"""Stranded-pad unit lap: a net still open after the reconciliation laps
because a pad of it is walled in by its neighbours' routes is routed again
together with the nets whose copper lies round that pad (pair_exchange.
stranded_unit, route._stranded_pad_lap).

The field case: a pad of a dense row routes last and finds every exit taken
by its neighbours' copper; each lap re-routes the open net alone against the
same walls. Re-routing the open net and its neighbours as one unit, the open
net first, closes it, and the neighbours find their way round.

Rows:
  1. unit: copper_hits counts segments clipped by a box and vias in it;
     crossers_in_box keeps its order on top of it.
  2. unit: stranded_margin is two track channels of the RUN's rules (track
     width + clearance, twice) and pad_box grows a pad by it -- hostile
     (coarse) rules reach a neighbour fine rules do not.
  3. unit: stranded_unit takes the net, its pair partner, then the nets by
     copper in the boxes, most first, each with its partner; a neighbour
     whose partner may not be ripped stays out; the cap holds.
  4. the lap: on a one-layer board where a neighbour's route walls in the
     open net's pad (the lap's kwargs as route.py's laps pass them: no
     reconcile, no pre-existing rips; the failed
     pad graded is the far one, so the box must cover both link ends), the lap closes the net and keeps the board; with the
     far pad walled by held copper it keeps nothing and the file is
     byte-identical.
  5. the lap with fine rules: the box no longer reaches the neighbour, the
     unit is the open net alone and nothing is kept (the margin is the
     run's, not a constant).

    python3 tests/test_stranded_unit_lap.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import pair_exchange as px                                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

px.opt_in_reset('board')  # these rows run the opt-in (board) path, #2244

FAILS = []


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def row1_copper_hits():
    box = (0.0, 0.0, 10.0, 2.0)
    segs = [('VBUS', -5.0, 1.0, 15.0, 1.0), ('VBUS', 15.0, 1.0, 15.0, 9.0),
            ('CC1', 5.0, 1.5, 5.0, 8.0), ('FAR', 20.0, 20.0, 30.0, 20.0),
            ('DIAG', -1.0, 5.0, 5.0, -1.0), ('MISS', -2.0, 3.0, 3.0, 8.0),
            ('/D+', 1.0, 1.0, 2.0, 1.0)]
    vias = [('VBUS', 3.0, 1.0), ('GND', 50.0, 50.0)]
    hits = px.copper_hits(segs, vias, box, ['/D+'])
    check(hits == {'VBUS': 2, 'CC1': 1, 'DIAG': 1}, f'hits {hits}')
    got = px.crossers_in_box(segs, vias, box, ['/D+'])
    check(got == ['VBUS', 'CC1', 'DIAG'], f'crossers by hits {got}')


def row2_margin_from_rules():
    check(abs(px.stranded_margin(0.25, 0.2) - 0.9) < 1e-9, 'margin 2*(w+c)')
    fine = px.pad_box(0.0, 0.0, 0.4, px.stranded_margin(0.1, 0.1))
    coarse = px.pad_box(0.0, 0.0, 0.4, px.stranded_margin(0.5, 0.5))
    check(fine == (-0.8, -0.8, 0.8, 0.8), f'fine box {fine}')
    check(coarse == (-2.4, -2.4, 2.4, 2.4), f'coarse box {coarse}')
    segs = [('NB', -5.0, 1.5, 5.0, 1.5)]
    names = ['A', 'NB']
    check(px.stranded_unit('A', [fine], segs, [], names) == ['A'],
          'fine rules: neighbour 1.5 mm off is outside the box')
    check(px.stranded_unit('A', [coarse], segs, [], names) == ['A', 'NB'],
          'hostile (coarse) rules: the same neighbour is in the unit')


def row3_unit():
    box = (0.0, 0.0, 10.0, 10.0)
    segs = [('B', 1, 1, 9, 1), ('C_P', 1, 2, 9, 2), ('C_P', 1, 3, 9, 3),
            ('D', 1, 4, 9, 4), ('E_P', 1, 5, 9, 5), ('A', 1, 6, 9, 6)]
    names = ['A', 'A_N', 'B', 'C_P', 'C_N', 'D', 'E_P', 'E_N']
    u = px.stranded_unit('A', [box], segs, [], names)
    check(u == ['A', 'B', 'C_P', 'C_N', 'D', 'E_P', 'E_N'] or
          u == ['A', 'C_P', 'C_N', 'B', 'D', 'E_P', 'E_N'],
          f'most copper first, partners kept with their leg {u}')
    check(u.index('C_P') < u.index('B'), f'C_P (2 hits) before B (1) {u}')
    u = px.stranded_unit('A', [box], segs, [], names,
                         allowed=lambda n: n != 'E_N')
    check('E_P' not in u, f'a pair is never split {u}')
    u = px.stranded_unit('A', [box], segs, [], names, cap=3)
    check(u == ['A', 'C_P', 'C_N'], f'cap 3 {u}')
    names2 = ['X_P', 'X_N', 'B']
    u = px.stranded_unit('X_P', [box], [('B', 1, 1, 2, 1)], [], names2)
    check(u == ['X_P', 'X_N', 'B'], f'open leg brings its partner {u}')


def _walled_board(wall_far=False):
    """One layer. HOLD: a held rectangle (x 10..30, y 5..25) round all.
    A: pads at (20, 8) and (20, 22). B: pads at (10.65, 9) and (10.65, 18)
    against the left wall; its route runs right just under A's top pad, down
    the right wall and back, closing every way out of A's top pad. A is
    unrouted (open). With `wall_far`, a held ring also closes A's far pad."""
    b = RoutingBoard(w=40, h=30, layers=('F.Cu',))
    b.pad('U1', 20.0, 8.0, 'A')
    b.pad('U2', 20.0, 22.0, 'A')
    b.pad('U3', 10.65, 9.0, 'B')
    b.pad('U4', 10.65, 18.0, 'B')
    for a, c in (((10.65, 9.0), (29.5, 9.0)), ((29.5, 9.0), (29.5, 18.0)),
                 ((29.5, 18.0), (10.65, 18.0))):
        b.seg(a[0], a[1], c[0], c[1], 'B', w=0.25)
    b.ring([(10.0, 5.0), (30.0, 5.0), (30.0, 25.0), (10.0, 25.0)], 'HOLD',
           w=0.3, locked=True)
    if wall_far:
        b.ring([(18.6, 20.6), (21.4, 20.6), (21.4, 23.4), (18.6, 23.4)],
               'HOLD', w=0.3, locked=True)
    return b.text()


def _held(c):
    return [x for x in c if x != 'HOLD']


def _run_lap(text, tmp, rules=(0.25, 0.2)):
    import route
    path = os.path.join(tmp, 'walled.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    before = open(path, 'rb').read()
    route.batch_route._targets_left_open = {
        'A': {'boxed_in': True, 'blockers': ['B']}}
    route.batch_route._victims_left_open = None
    rk = dict(grid_step=0.05, track_width=rules[0], clearance=rules[1],
              layers=['F.Cu'], via_size=0.6, via_drill=0.3,
              final_reconcile=False, rip_preexisting=False)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        n = route._stranded_pad_lap(path, rk, _held)
    log = buf.getvalue()
    after = open(path, 'rb').read()
    left = [f for f in os.listdir(tmp) if 'unitlap' in f]
    tlo = route.batch_route._targets_left_open
    return n, log, before, after, path, left, tlo


def _open_nets(path):
    from kicad_parser import parse_kicad_pcb
    from improvement_gate import grade_nets
    pcb = parse_kicad_pcb(path)
    ids = [i for i in pcb.pads_by_net if i]
    return sorted(pcb.nets[i].name for i, r in grade_nets(pcb, ids).items()
                  if r['broken'])


def row4_lap():
    tmp = tempfile.mkdtemp(prefix='unitlap-')
    try:
        n, log, before, after, path, left, tlo = _run_lap(_walled_board(), tmp)
        check('unit A, B' in log, f'unit is A then B ({log.strip()[:200]})')
        check(n == 1, f'lap closed the open net (returned {n})')
        check('kept' in log and 'not kept' not in log, 'lap kept its copy')
        check(before != after, 'board file replaced')
        check(_open_nets(path) == [], f'nothing open after ({_open_nets(path)})')
        check('A' not in (tlo or {}), 'A no longer left open')
        check(not left, f'no .unitlap siblings left ({left})')
        shutil.rmtree(tmp, ignore_errors=True)
        tmp = tempfile.mkdtemp(prefix='unitlap-')
        n, log, before, after, path, left, tlo = _run_lap(
            _walled_board(wall_far=True), tmp)
        check(n == 0, f'walled far pad: lap closes nothing (returned {n})')
        check('not kept' in log, 'walled far pad: copy rejected')
        check(before == after, 'walled far pad: file byte-identical')
        check('A' in (tlo or {}), 'walled far pad: A still left open')
        check(not left, f'no .unitlap siblings left ({left})')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def row5_fine_rules():
    tmp = tempfile.mkdtemp(prefix='unitlap-')
    try:
        n, log, before, after, path, left, tlo = _run_lap(
            _walled_board(), tmp, rules=(0.1, 0.1))
        check('unit A;' in log, f'fine rules: unit is A alone ({log.strip()[:200]})')
        check(n == 0 and before == after,
              f'fine rules: nothing kept, file byte-identical (returned {n})')
        check(not left, f'no .unitlap siblings left ({left})')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def row6_state_and_raise():
    """The sub-runs route at nominal rules (escalation 'off', terminal
    escalation off); an exception inside the lap ends it without escaping,
    the board stays and every batch_route state the caller reads (left-open
    targets, forced-link hints and landings) and the escalation knobs come
    back as they were."""
    import route
    import env_knobs
    import fab_tiers
    tmp = tempfile.mkdtemp(prefix='unitlap-')
    real = route.batch_route
    seen = []

    def fake(*a, **k):
        seen.append((fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION))
        real._forced_link_landed = ['from-a-copy']
        raise RuntimeError('boom')

    knobs = (fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION)
    real._forced_link_hints = {'X': 'hint'}
    real._forced_link_landed = ['from-the-run']
    fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION = 'fab', True
    try:
        route.batch_route = fake
        for attr in ('_targets_left_open', '_victims_left_open',
                     '_forced_link_hints', '_forced_link_landed'):
            setattr(fake, attr, getattr(real, attr, None))
        path = os.path.join(tmp, 'walled.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(_walled_board())
        before = open(path, 'rb').read()
        fake._targets_left_open = {'A': {'boxed_in': True}}
        rk = dict(grid_step=0.05, track_width=0.25, clearance=0.2,
                  layers=['F.Cu'], via_size=0.6, via_drill=0.3,
                  final_reconcile=False, rip_preexisting=False)
        buf = io.StringIO()
        raised = None
        with contextlib.redirect_stdout(buf):
            try:
                n = route._stranded_pad_lap(path, rk, _held)
            except Exception as e:
                raised, n = e, None
        check(seen and all(x == ('off', False) for x in seen),
              f'sub-runs at escalation off, terminal off ({seen})')
        check(raised is None and n == 0,
              f'a raise inside stays inside, nothing closed ({raised}, {n})')
        check(open(path, 'rb').read() == before, 'board byte-identical')
        check((fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION)
              == ('fab', True), 'escalation knobs restored')
        check(fake._forced_link_landed == ['from-the-run']
              and fake._forced_link_hints == {'X': 'hint'},
              f'forced-link state restored ({fake._forced_link_landed})')
        check(fake._targets_left_open == {'A': {'boxed_in': True}},
              'left-open targets restored')
        check(not [f for f in os.listdir(tmp) if 'unitlap' in f],
              'no .unitlap siblings left')
    finally:
        route.batch_route = real
        fab_tiers._ESCALATION, env_knobs.TERMINAL_ESCALATION = knobs
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    row1_copper_hits()
    row2_margin_from_rules()
    row3_unit()
    row4_lap()
    row5_fine_rules()
    row6_state_and_raise()
    print('FAILED: %d' % len(FAILS) if FAILS else 'ALL PASS')
    sys.exit(1 if FAILS else 0)
