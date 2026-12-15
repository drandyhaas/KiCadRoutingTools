#!/usr/bin/env python3
"""#1853 follow-up: `check_drc._hole_rule_reach` must read a rule's CONDITION.

The reach prices a VIA escape's copper-to-hole spacing -- `fanout_hole_rule`
re-escapes a ball at `reach - ring` (line 142) -- so a `hole_clearance` rule
that cannot bind a via must not set it. The function was a blind max over every
rule carrying the constraint, filtering only on `severity`, so a PTH-PAD rule
set the clearance demanded of a VIA.

Measured on ionboard U301 (Lattice caBGA-554, 0.8 mm pitch, 240 signal balls),
whose `.kicad_dru` carries a 0.30 mm inner-layer PTH-pad rule (IN-PTH-CU)
alongside the 0.20/0.22 mm via rules:

    reach 0.30 (buggy) -> re-escape at 0.30 - 0.05 = 0.25 mm copper clearance
                          79/103 balls re-escaped, 24 failed -> 220/240 escaped
    reach 0.22 (fixed) -> re-escape at 0.22 - 0.05 = 0.17 mm
                         103/103 balls re-escaped,  0 failed -> 240/240 escaped

Balls whose nearest foreign copper sat 0.67 mm away -- four times the clearance
they were refused for -- were dropped from the fan-out.

Synthetic (always runs): a via rule at 0.20 mm plus one other rule, read for the
reach a VIA must satisfy. The other rule is scoped to pads in three ways, and
none may move the reach off 0.20. The control arm (via rule alone) proves the
0.20 is being read at all, so a broken import cannot pass this test silently.

    python3 tests/test_1853_hole_reach_via_scoped.py
"""
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from design_rules import DesignRules, RuleItem, parse_condition_maybe, rule_may_match  # noqa: E402
from check_drc import _hole_rule_reach                                               # noqa: E402

failures = []

VIA_RULE = '''(rule "via_hole_to_copper"
\t(severity error)
\t(condition "A.Type == 'Via'")
\t(constraint hole_clearance (min 0.20mm)))'''

#: label -> the second rule, and the reach a VIA must still get (0.20).
#: Every one of these is scoped to a PAD, so not one can bind a via.
OTHER_RULES = {
    'pth pad, any B': '''(rule "pth_hole_to_inner_copper"
\t(severity error)
\t(layer inner)
\t(condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'")
\t(constraint hole_clearance (min 0.30mm)))''',
    'pth pad, vs pad only': '''(rule "pth_hole_to_inner_copper"
\t(severity error)
\t(layer inner)
\t(condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole' && B.Type == 'Pad'")
\t(constraint hole_clearance (min 0.30mm)))''',
    'npth mechanical pad': '''(rule "npth_hole_to_copper"
\t(severity error)
\t(condition "A.Type == 'Pad' && A.Pad_Type == 'NPTH, mechanical'")
\t(constraint hole_clearance (min 0.50mm)))''',
}

COPPER = ['F.Cu', 'In1.Cu', 'B.Cu']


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


def check(label, got, want):
    if got != want:
        failures.append(f'{label}: reach {got!r}, expected {want!r}')
        print(f'  FAIL {label}: {got!r} != {want!r}')
    else:
        print(f'  ok   {label}: {got!r}')


print('control: the via rule alone is read (so a broken import cannot pass)')
check('via rule only', reach_of(VIA_RULE), 0.20)

print('a pad-scoped rule must not price a via')
for label, other in OTHER_RULES.items():
    check(label, reach_of(VIA_RULE + '\n' + other), 0.20)

print('a via-scoped rule still counts (the reach is not simply zeroed)')
check('via vs zone 0.22', reach_of(VIA_RULE + '''
(rule "guide_plane_hole_clearance"
\t(severity error)
\t(condition "A.Type == 'Via' && B.Type == 'Zone' && A.NetName != B.NetName")
\t(constraint hole_clearance (min 0.22mm)))'''), 0.22)

print('PTH pads keep their own value (graded by HoleRuleBinder.bind, not here)')
# The same DRU the reach arms use, read for a PTH PAD instead of a via: the
# 0.30 mm inner-layer rule must still bind, or the fix would have weakened a
# real fab rule rather than scoping it.
PTH_DRU = VIA_RULE + '\n' + OTHER_RULES['pth pad, any B']
dr = DesignRules.from_project(None, staged(PTH_DRU), copper_layers=COPPER)
pth = RuleItem(type='pad', pad_type='thru_hole')
trk = RuleItem(type='track')
best = 0.0
for r in dr.rules:
    spec = r.constraints.get('hole_clearance')
    if not spec or r.severity in ('ignore', 'exclusion'):
        continue
    if rule_may_match(r, parse_condition_maybe(r.condition_src), pth, trk,
                      'In1.Cu', COPPER) is not False:
        best = max(best, spec.get('min') or 0.0)
check('pth pad on an inner layer', best, 0.30)

if failures:
    print(f'\nFAILED ({len(failures)}):')
    for f in failures:
        print('  ' + f)
    sys.exit(1)
print('\nPASS')
