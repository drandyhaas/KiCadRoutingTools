#!/usr/bin/env python3
"""A via that is tried for a walled-in pad and not laid leaves nothing on the run's books.

A pad walled in on its own layer is given a small via of its own, and the route is tried again from it
(_route_with_via_unblock). The tap that places the via writes down what it placed it at: a clearance below the run's, a
smaller via. Where the route fails all the same the via is dropped, but the record stayed: the smallest clearance the run
used is the DRC floor written beside the board, so it fell for copper that is not there, and the summary named a narrowing
no copper has.

Checks, on the pocket of test_unblock_via_retry_h2h (the search and the wrapper are the real ones; what the tap writes down
is written by a stand-in):
  1. the via is laid: its clearance is the run's smallest and is named;
  2. it is not laid: the books say what they said before, a record from before it included;
  3. what is said again and again is one row that counts (a search that asked for a via at each place in a row of pads wrote
     40,000 alike into every summary of a run), another net, size or place has its own, and so has one of which more is
     said; and what was only tried is off the count too.

    python3 tests/test_via_not_laid_off_the_books.py
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

import clearance_ledger                                      # noqa: E402
import fab_tiers                                             # noqa: E402
import plane_pad_tap                                         # noqa: E402
import single_ended_routing as ser                           # noqa: E402
import test_unblock_via_retry_h2h as retry                   # noqa: E402

fails = []


def check(label, ok, detail):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}: {detail}")
    if not ok:
        fails.append(label)


def books(b_open, before=None):
    """What the run's books say after one try in the pocket, B.Cu open B_OPEN cells round the pad: (the smallest clearance,
    the board's, the narrowings named); BEFORE: a clearance the run had used already"""
    boards, make, register = [], retry.make_pcb, ser._register_unblock_via

    def make_pcb(**k):
        boards.append(make(**k))
        if before:
            plane_pad_tap.note_clearance_used(boards[0], before)
        return boards[0]

    def placed(*a):
        plane_pad_tap.note_clearance_used(boards[0], 0.1, net_id=1, requested=0.15, site='tap')
        return register(*a)
    clearance_ledger.reset()
    fab_tiers.reset_ledger()
    retry.make_pcb, ser._register_unblock_via = make_pcb, placed
    try:
        res, _log = retry.unblock(retry.build_map(b_open=b_open))
    finally:
        retry.make_pcb, ser._register_unblock_via = make, register
    return (res[0] is not None, len(retry.PLACED), clearance_ledger.get_min(), boards[0].board_info.min_clearance_used,
            [r['kind'] for r in fab_tiers._LEDGER['narrowed']])


check('1. a via that is laid is on the books', (got := books(retry.B_OPEN)) == (True, 1, 0.1, 0.1, ['clearance']), got)
check('2. one that is not is off them again', (got := books(retry.WALL + 2)) == (False, 1, None, None, []), got)
check('2. what was on them before stays', (got := books(retry.WALL + 2, before=0.12)) == (False, 1, 0.12, 0.12, []), got)

fab_tiers.reset_ledger()
note = fab_tiers.note_narrowing
for net, to, site in [(None, 0.47, 'clamp'), (3, 0.3, 'tap')] * 50 + [(None, 0.4, 'clamp'), (4, 0.3, 'tap')]:
    note(net, 'via_diameter', 0.6, to, site)
rows = lambda: [(r['net'], r['delivered'], r['site'], r['count']) for r in fab_tiers._LEDGER['narrowed']]                     # noqa: E731
want = [(3, 0.3, 'tap', 50), (4, 0.3, 'tap', 1), (None, 0.4, 'clamp', 1), (None, 0.47, 'clamp', 50)]
by_net = lambda its: sorted(its, key=lambda r: (r[0] is None, r[0] or 0, r[1]))                                               # noqa: E731
check('3. the same said again counts on, each of another kind by itself', by_net(rows()) == want and fab_tiers.escalation_summary()['count'] == 102, rows())
back = clearance_ledger.undo_from_here(types.SimpleNamespace(min_clearance_used=None))
note(3, 'via_diameter', 0.6, 0.3, 'tap')
note(5, 'via_diameter', 0.6, 0.3, 'tap')
fab_tiers.annotate_narrowing(rule='a rule')
note(5, 'via_diameter', 0.6, 0.3, 'tap')
check('3. one of which more was said stays by itself', [r.get('rule') for r in fab_tiers._LEDGER['narrowed'] if r['net'] == 5] == ['a rule', None], fab_tiers._LEDGER['narrowed'][-2:])
back()
check('3. what was only tried is off the count', by_net(rows()) == want, rows())
fab_tiers.reset_ledger()

if fails:
    print(f'\nFAILED: {fails}')
    sys.exit(1)
print('\nALL PASSED')
