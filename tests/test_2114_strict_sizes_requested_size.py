#!/usr/bin/env python3
"""#2114: the `--strict-sizes` line names the size a net was measured against.

`route.py --track-width 0.1 --strict-sizes` on the CM4 carrier exited 3 with

    1 feature(s) on 1 net(s) delivered below the requested size
    (smallest track width 0.1667 mm)

and 0.1667 is ABOVE the 0.1 the run asked for, so the line reads as a false
positive. The ledger row was real: HDMI_CEC is in the board's Default class
(0.2 mm), the input carried a 0.2 mm track, and the terminal neck delivered
0.1667 of it -- below the NET's request, not the run's. The diagnostic is
correct; only its wording hid which request it measured. The line now prints
the requested size beside the delivered one.

    python3 tests/test_2114_strict_sizes_requested_size.py
"""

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


def test_the_line_names_the_size_the_net_asked_for():
    # set_escalation_policy also clears the ledger, so each check starts clean.
    ft.set_escalation_policy('off', {})
    ft.note_narrowing(1, 'track_width', 0.2, 0.1667, 'terminal neck',
                      net_name='HDMI_CEC')
    line = ft.escalation_report_line()
    return (_check('the line names the delivered size',
                   'smallest track width 0.1667 mm' in line, line)
            and _check('it names the request the row measured',
                       '0.2 mm requested' in line, line))


def test_two_requests_of_one_kind_are_both_named():
    ft.set_escalation_policy('off', {})
    ft.note_narrowing(1, 'track_width', 0.2, 0.1667, 'terminal neck')
    ft.note_narrowing(2, 'track_width', 0.5, 0.2, 'power neck')
    line = ft.escalation_report_line()
    return (_check('both requests are named', '0.2' in line and '0.5' in line,
                   line)
            and _check('the smallest delivered width is named',
                       '0.1667' in line, line))


def test_a_clean_run_keeps_the_line_empty():
    ft.set_escalation_policy('off', {})
    return _check('a run that narrowed nothing prints no line',
                  ft.escalation_report_line() == '')


def main():
    policy, floors = ft.get_escalation_policy()
    try:
        results = [
            test_the_line_names_the_size_the_net_asked_for(),
            test_two_requests_of_one_kind_are_both_named(),
            test_a_clean_run_keeps_the_line_empty(),
        ]
    finally:
        ft.set_escalation_policy(policy, floors)
    if not all(results):
        print(f'\nFAIL ({sum(1 for r in results if not r)})')
        return 1
    print('\nAll checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
