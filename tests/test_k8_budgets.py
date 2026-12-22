#!/usr/bin/env python3
"""Per-board budgets of the passes that move other nets' routes: the
stranded-pad unit lap (route._stranded_pad_lap) and the rescue exchange
(net_rescue._exchange_gap). On a board whose leftovers cannot move, both
search much and keep nothing; the budgets stop that spending.

Rows:
  1. the constants live in routing_defaults, one place: 3 lap units not
     kept, 8 exchange pocket asks not kept, a limit on the nets round a gap's end.
  2. pockets, nets round the ends: a gap an end of which is boxed by the
     routes of more nets than the limit (within two track channels of the run's
     rules) is not asked for its pockets (no search runs, a 'skipped' line says
     why); at the limit it is asked, however many more the window lifts.
  3. pockets, not kept: each ask that finds no way spends one; after the
     budget the next gap's pockets are not asked and the 'budget spent' line is
     printed once; budget_reset fills it again. The gap's whole box, which the
     default path asks too, is asked past both limits and spends nothing.
  4. the lap, spent: with the lap budget spent the lap stops before its
     first unit (no sub-run, file byte-identical, the net still left open);
     reset, the same board's unit runs and its not-kept spends one.
  5. hostile (coarse) rules: the lap under large width and clearance spends
     the budget the same way -- the count is of units kept, never of rules.

    python3 tests/test_k8_budgets.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace as NS

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import net_rescue                                               # noqa: E402
import pair_exchange as px                                      # noqa: E402
import protected_nets                                           # noqa: E402
import rip_restore                                              # noqa: E402
import routing_defaults as defaults                             # noqa: E402
from test_stranded_unit_lap import _walled_board, _held         # noqa: E402

px.opt_in_reset('board')  # these rows run the opt-in (board) path, #2244

FAILS = []


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def seg(x0, y0, x1, y1, net, w=0.1):
    return NS(start_x=x0, start_y=y0, end_x=x1, end_y=y1, width=w, net_id=net)


def row1_constants():
    print('1. constants')
    check(defaults.STRANDED_LAP_NOT_KEPT_BUDGET == 3, 'lap budget 3')
    check(defaults.EXCHANGE_NOT_KEPT_BUDGET == 8, 'exchange budget 8')
    check(defaults.EXCHANGE_MAX_NETS == 8, 'exchange: at most 8 nets round an end')


def _exchange_state(n_nets):
    """Net 1's gap (0,0)-(4,0); `n_nets` other nets each routed across it within two track channels of its
    end (0,0) (track 0.1 + clearance 0.15, twice: 0.5 mm), and one net far off the ends, mid-gap."""
    xs = [-0.45 + 0.9 * i / max(n_nets - 1, 1) for i in range(n_nets)]
    others = [seg(x, -3.0, x, 3.0, net=10 + i) for i, x in enumerate(xs)]
    others.append(seg(2.0, -3.0, 2.0, 3.0, net=10 + n_nets))
    n_nets += 1
    pcb = NS(segments=list(others), vias=[], zones=[],
             nets={1: NS(name='A'), **{10 + i: NS(name=f'N{i}') for i in range(n_nets)}})
    state = NS(pcb_data=pcb, config=NS(via_size=0.45, clearance=0.15, track_width=0.1),
               routed_results={10 + i: {'new_segments': [s], 'new_vias': []}
                               for i, s in enumerate(others)})
    return state


def _with_fakes(fn):
    saved = (protected_nets.exchange_refusal, net_rescue._attempt_edge)
    calls = []
    try:
        protected_nets.exchange_refusal = lambda _p, _n: None
        net_rescue._attempt_edge = lambda *_a, **_k: (calls.append(1), (None, None))[1]
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            out = fn()
        return out, calls, buf.getvalue()
    finally:
        protected_nets.exchange_refusal, net_rescue._attempt_edge = saved


GAP = (0, 0.0, 0.0, 4.0, 0.0)
BOX = [(-1.0, -1.0, 5.0, 1.0)]
POCKETS = [(-1.0, -1.0, 2.5, 1.0), (3.0, -1.0, 5.0, 1.0)]  # (the first reaches the mid-gap net)


def row2_nets_lifted():
    print('2. exchange: nets round the ends')
    px.budget_reset()
    k = defaults.EXCHANGE_MAX_NETS
    stk = _exchange_state(k + 1)
    out, calls, log = _with_fakes(lambda: net_rescue._exchange_gap(stk, 1, GAP, None, {}, boxes=POCKETS))
    check(out is None and not calls, f'{k + 1} nets: not asked ({calls})')
    check(f'exchange skipped (pockets): an end of the gap boxed by the routes of {k + 1} net(s)' in log,
          f'{k + 1} nets: says why ({log.strip()})')
    check(px.budget_spent('exchange') == 0, 'a skip spends nothing')
    check(len(stk.pcb_data.segments) == k + 2, 'board as it was')
    st2 = _exchange_state(k)
    out, calls, log = _with_fakes(lambda: net_rescue._exchange_gap(st2, 1, GAP, None, {}, boxes=POCKETS))
    check(len(calls) == 1 and f'of {k + 1} net(s) lifted, no way' in log,
          f'{k} nets round the end (one more mid-gap): asked ({log.strip()})')
    check(px.budget_spent('exchange') == 1, 'its no-way spent one')


def row3_not_kept():
    print('3. exchange: budget of asks not kept')
    px.budget_reset()
    st = _exchange_state(1)
    budget = defaults.EXCHANGE_NOT_KEPT_BUDGET

    def run():
        return [net_rescue._exchange_gap(st, 1, GAP, None, {}, boxes=POCKETS) for _ in range(budget + 3)]
    outs, calls, log = _with_fakes(run)
    check(all(o is None for o in outs), 'nothing kept')
    check(len(calls) == budget, f'{budget} asks searched, then none ({len(calls)})')
    check(log.count('exchange budget spent') == 1, 'budget-spent line once')
    check(log.count('exchange (pockets)') == budget, 'one fire line per ask')
    outs, calls, log = _with_fakes(lambda: net_rescue._exchange_gap(st, 1, GAP, None, {}, boxes=BOX))
    check(len(calls) == 1 and px.budget_spent('exchange') == budget,
          'budget spent: the whole box is still asked, as the default path asks it, and spends nothing')
    crowded = _exchange_state(defaults.EXCHANGE_MAX_NETS + 1)
    outs, calls, log = _with_fakes(lambda: net_rescue._exchange_gap(crowded, 1, GAP, None, {}, boxes=BOX))
    check(len(calls) == 1 and 'skipped' not in log, 'too many nets round an end: the whole box is still asked')
    px.budget_reset()
    outs, calls, log = _with_fakes(lambda: net_rescue._exchange_gap(st, 1, GAP, None, {}, boxes=POCKETS))
    check(len(calls) == 1, 'reset: asked again')


def _lap(text, rules, batch_calls):
    import route
    tmp = tempfile.mkdtemp(prefix='k8budget-')
    try:
        path = os.path.join(tmp, 'walled.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(text)
        before = open(path, 'rb').read()
        route.batch_route._targets_left_open = {'A': {'boxed_in': True, 'blockers': ['B']}}
        route.batch_route._victims_left_open = None
        rk = dict(grid_step=0.05, track_width=rules[0], clearance=rules[1], layers=['F.Cu'],
                  via_size=0.6, via_drill=0.3, final_reconcile=False, rip_preexisting=False)
        real = route.batch_route

        def counting(*a, **k):
            batch_calls.append(a[2])
            return real(*a, **k)
        for attr in ('_targets_left_open', '_victims_left_open', '_forced_link_hints',
                     '_forced_link_landed'):
            setattr(counting, attr, getattr(real, attr, None))
        route.batch_route = counting
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                n = route._stranded_pad_lap(path, rk, _held)
        finally:
            tlo = counting._targets_left_open
            route.batch_route = real
            real._targets_left_open = None
        return n, buf.getvalue(), before == open(path, 'rb').read(), tlo
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def row4_lap_spent():
    print('4. the lap: budget spent')
    px.budget_reset()
    for _ in range(defaults.STRANDED_LAP_NOT_KEPT_BUDGET):
        px.budget_spend('lap')
    calls = []
    n, log, same, tlo = _lap(_walled_board(wall_far=True), (0.25, 0.2), calls)
    check(n == 0 and not calls, f'no unit routed ({calls})')
    check('Stranded-pad lap: budget spent (3 unit(s) not kept' in log, f'says so ({log.strip()[:160]})')
    check(same and 'A' in (tlo or {}), 'file byte-identical, A still left open')
    px.budget_reset()
    calls = []
    n, log, same, tlo = _lap(_walled_board(wall_far=True), (0.25, 0.2), calls)
    check(calls and 'not kept' in log and same, f'reset: the unit runs, not kept ({log.strip()[:160]})')
    check(px.budget_spent('lap') == 1, f'its not-kept spent one ({px.budget_spent("lap")})')


def row5_hostile_rules():
    print('5. hostile (coarse) rules')
    px.budget_reset()
    calls = []
    n, log, same, tlo = _lap(_walled_board(wall_far=True), (0.4, 0.35), calls)
    check(n == 0 and same, 'coarse rules: nothing kept, file byte-identical')
    check(px.budget_spent('lap') == (1 if calls else 0),
          f'coarse rules: spent once per unit not kept ({px.budget_spent("lap")}, {len(calls)} sub-run(s))')


if __name__ == '__main__':
    row1_constants()
    row2_nets_lifted()
    row3_not_kept()
    row4_lap_spent()
    row5_hostile_rules()
    print('FAILED: %d' % len(FAILS) if FAILS else 'ALL PASS')
    sys.exit(1 if FAILS else 0)
