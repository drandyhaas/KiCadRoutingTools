#!/usr/bin/env python3
"""#2113: pinning an explicit via drill up to the fab floor keeps the board's
annular ring.

`--via-size 0.25 --via-drill 0.1 --escalation off --fab-tier advanced` on a
board whose project declares `min_via_annular_width = 0.075` shipped 464 vias
at 0.25/0.15: the drill was pinned up to the advanced rung's 0.15, the size
stayed at the explicit 0.25, and the ring became (0.25 - 0.15) / 2 = 0.05 mm.
KiCad graded 98 `annular_width` errors against the input project.

The pin-up itself is by design (an explicit request is floored at the
physical fab floor, with a warning). The defect is that the pin manufactured
copper below the BOARD's declared ring. The size now grows to hold that ring,
like the #502 aspect-ratio drill raise; an explicit pair that needs no pin is
left exactly as asked.

    python3 tests/test_2113_via_drill_pin_keeps_board_ring.py
"""

import contextlib
import io
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import fab_tiers as ft  # noqa: E402


def _check(label, cond, detail=''):
    if cond:
        print(f'PASS {label}')
        return True
    print(f'FAIL {label}' + (f': {detail}' if detail else ''))
    return False


def _pin(**kw):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        pinned = ft.enforce_fab_floors(4, **kw)
    return pinned, out.getvalue()


def test_a_pinned_drill_keeps_the_boards_annular_ring():
    ft.set_escalation_policy('off', {'annular': 0.075})
    pinned, log = _pin(via_size=0.25, via_drill=0.1)
    return (_check('the drill is pinned up and the size holds the board ring',
                   pinned.get('via_drill') == 0.15
                   and pinned.get('via_size') == 0.30, pinned)
            and _check('the line names both values and the ring',
                       '--via-drill 0.1' in log and '--via-size 0.25' in log
                       and '0.075' in log, log))


def test_without_a_board_ring_the_fab_ring_is_the_floor():
    ft.set_escalation_policy('off', {})
    pinned, _ = _pin(via_size=0.25, via_drill=0.1)
    return _check('without a board ring only the drill is pinned',
                  pinned == {'via_drill': 0.15}, pinned)


def test_an_explicit_pair_that_needs_no_pin_is_left_as_asked():
    ft.set_escalation_policy('off', {'annular': 0.075})
    pinned, _ = _pin(via_size=0.25, via_drill=0.15)
    return _check('a legal pair is left exactly as asked', pinned == {}, pinned)


def test_pinning_another_param_leaves_the_via_pair_alone():
    # The board ring applies only when the FAB FLOOR pinned the via pair. A
    # track width pinned on its own must not grow a via the operator asked for.
    ft.set_escalation_policy('off', {'annular': 0.075})
    pinned, log = _pin(track_width=0.05, via_size=0.25, via_drill=0.15)
    return (_check('an unrelated pin leaves the via pair out of the result',
                   'via_size' not in pinned and 'via_drill' not in pinned,
                   pinned)
            and _check('the unrelated pin is reported',
                       bool(pinned.get('track_width')), pinned)
            and _check('no via-size pin is warned',
                       'pinning --via-size' not in log, log))


def test_an_override_that_permits_the_drill_needs_no_pin():
    ft.set_default_fab_tier('standard', {'via_drill': 0.1,
                                        'via_diameter': 0.25,
                                        'annular': 0.075})
    ft.set_escalation_policy('off', {'annular': 0.075})
    pinned, _ = _pin(via_size=0.25, via_drill=0.1)
    return _check('an override that permits the drill pins nothing',
                  pinned == {}, pinned)


def main():
    tier, overrides = ft.get_default_fab_tier()
    policy, floors = ft.get_escalation_policy()
    try:
        results = []
        for test in (test_a_pinned_drill_keeps_the_boards_annular_ring,
                     test_without_a_board_ring_the_fab_ring_is_the_floor,
                     test_an_explicit_pair_that_needs_no_pin_is_left_as_asked,
                     test_pinning_another_param_leaves_the_via_pair_alone,
                     test_an_override_that_permits_the_drill_needs_no_pin):
            ft.set_default_fab_tier(tier, overrides)
            results.append(test())
    finally:
        ft.set_default_fab_tier(tier, overrides)
        ft.set_escalation_policy(policy, floors)
    if not all(results):
        print(f'\nFAIL ({sum(1 for r in results if not r)})')
        return 1
    print('\nAll checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
