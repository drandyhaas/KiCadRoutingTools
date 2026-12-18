#!/usr/bin/env python3
"""#1853 follow-up: the reach gates, the failed rows price.

`check_drc._hole_rule_reach` is the on/off switch and search window of the
hole-rule gates (`HoleRuleGate`, `hole_rule_refusal`, `hole_rule_step_rows`,
and `bga_fanout`'s #1853 pass), so it stays a blind max over every
`hole_clearance` rule carrying the constraint, conditions unread. Narrowing it
to "rules that can bind a via" turned those gates off on a board whose only
hole rule is a PTH-pad rule -- and KiCad evaluates the pair both ways round, so
such a rule does bind a via beside a through-hole pin.

The over-strict PRICE the scoping was meant to fix is fixed where it belongs:
`fanout_hole_rule.hole_reescape` prices itself at the largest `required_mm`
among the rows that actually failed (via `hole_violation_rows`), not at the
board's widest rule. On a board carrying a 0.30 mm inner-layer PTH-pad rule
alongside the 0.20/0.22 mm via rules, a via escape that fails the 0.22 mm
via-vs-zone row re-escapes at 0.22 - 0.05 = 0.17 mm, while the 0.30 mm rule
still gates.

Checks:
  A. the reach is the blind max: a pad-scoped rule still sets it, and a board
     with no hole_clearance rule has no reach (the gates are off);
  B. the PRICE comes from the failed rows: a via whose hole stands inside a
     foreign track's hole rule is reported with that rule's `required_mm`,
     not with the board's widest.

    python3 tests/test_1853_hole_reach_via_scoped.py
"""
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from design_rules import DesignRules                                                   # noqa: E402
from check_drc import _hole_rule_reach, hole_rule_step_rows                            # noqa: E402
from fanout_hole_rule import hole_violation_rows                                       # noqa: E402
from kicad_parser import Segment, Via                                                  # noqa: E402

failures = []


def check(label, got, want):
    if got != want:
        failures.append(f'{label}: {got!r}, expected {want!r}')
        print(f'  FAIL {label}: {got!r} != {want!r}')
    else:
        print(f'  ok   {label}: {got!r}')


VIA_RULE = '''(rule "via_hole_to_copper"
\t(severity error)
\t(condition "A.Type == 'Via'")
\t(constraint hole_clearance (min 0.20mm)))'''

PTH_RULE = '''(rule "pth_hole_to_inner_copper"
\t(severity error)
\t(layer inner)
\t(condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'")
\t(constraint hole_clearance (min 0.30mm)))'''

TRK_RULE = '''(rule "via_hole_to_track"
\t(severity error)
\t(condition "A.Type == 'Via' && B.Type == 'Track'")
\t(constraint hole_clearance (min 0.22mm)))'''

CLEARANCE_ONLY = '''(rule "x" (constraint clearance (min 0.2mm)))'''

COPPER = ['F.Cu', 'B.Cu']


def staged(dru_text):
    """A temp dir holding `dru_text` as `board.kicad_dru`; the .kicad_pcb path."""
    d = tempfile.mkdtemp(prefix='hole_reach_')
    with open(os.path.join(d, 'board.kicad_dru'), 'w') as fh:
        fh.write(dru_text)
    return os.path.join(d, 'board.kicad_pcb')


def reach_of(dru_text):
    """`_hole_rule_reach` for a board whose only rules are `dru_text`."""
    dr = DesignRules.from_project(None, staged(dru_text), copper_layers=COPPER)
    return _hole_rule_reach(dr)


class _Net:
    def __init__(self, name):
        self.name = name


class _Board:
    """The least a board needs for `hole_rule_step_rows` to price one row."""
    def __init__(self):
        self.nets = {1: _Net('A'), 2: _Net('B')}
        self.vias, self.segments, self.footprints = [], [], {}
        self.board_info = type('BI', (), {'copper_layers': COPPER})()


print('A. the reach is a BLIND MAX: a pad-scoped rule still sets it (it gates)')
check('via rule only', reach_of(VIA_RULE), 0.20)
check('via + pth pad rule', reach_of(VIA_RULE + '\n' + PTH_RULE), 0.30)
check('pth pad rule alone', reach_of(PTH_RULE), 0.30)
check('a board with no hole rule has no reach',
      reach_of(CLEARANCE_ONLY), 0.0)

print('B. the PRICE is the failed row\'s required_mm, not the widest rule')
# A via of net A whose hole stands inside a track of net B. The board also
# carries the 0.30 mm PTH-pad rule, but the row that failed is the 0.22 mm
# via-vs-track rule, so the re-escape must price at 0.22 (- ring).
pcb = _Board()
via = Via(x=0.0, y=0.0, size=0.25, drill=0.15, layers=COPPER, net_id=1)
trk = Segment(start_x=-1.0, start_y=0.10, end_x=1.0, end_y=0.10,
              width=0.15, layer='F.Cu', net_id=2)
dr = DesignRules.from_project(None, staged(VIA_RULE + '\n' + PTH_RULE + '\n' + TRK_RULE),
                              copper_layers=COPPER)
rows = hole_rule_step_rows(pcb, dr, [trk], [via])
reqs = sorted({float(r['required_mm']) for r, _c, _h in rows})
print(f'  rows found: {len(rows)}, priced: {reqs}')
check('the failed row prices the via rule (0.22), not the pad rule (0.30)',
      reqs, [0.22])
check('reach stays the blind max (gates on)', _hole_rule_reach(dr), 0.30)
priced = hole_violation_rows(pcb, dr, [trk], [via])
check('hole_violation_rows carries that required_mm (the re-escape price)',
      sorted({r for _ref, r in priced}), [0.22])

if failures:
    print(f'\nFAILED ({len(failures)}):')
    for f in failures:
        print('  ' + f)
    sys.exit(1)
print('\nPASS')
