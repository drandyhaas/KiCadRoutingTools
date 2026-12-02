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

    python3 -m pytest tests/test_2114_strict_sizes_requested_size.py -q
"""

import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import pytest  # noqa: E402

import fab_tiers as ft  # noqa: E402


@pytest.fixture(autouse=True)
def _isolated_run():
    policy, floors = ft.get_escalation_policy()
    ft.set_escalation_policy('off', {})
    yield
    ft.set_escalation_policy(policy, floors)


def test_the_line_names_the_size_the_net_asked_for():
    ft.note_narrowing(1, 'track_width', 0.2, 0.1667, 'terminal neck',
                      net_name='HDMI_CEC')
    line = ft.escalation_report_line()
    assert 'smallest track width 0.1667 mm' in line, line
    assert '0.2 mm requested' in line, line


def test_two_requests_of_one_kind_are_both_named():
    ft.note_narrowing(1, 'track_width', 0.2, 0.1667, 'terminal neck')
    ft.note_narrowing(2, 'track_width', 0.5, 0.2, 'power neck')
    line = ft.escalation_report_line()
    assert '0.2' in line and '0.5' in line, line
    assert '0.1667' in line, line


def test_a_clean_run_keeps_the_line_empty():
    assert ft.escalation_report_line() == ''
