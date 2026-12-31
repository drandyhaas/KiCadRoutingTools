#!/usr/bin/env python3
"""The plugin takes over what a chain gave a net at a high voltage (py_router/high_voltage.py; tests/test_high_voltage.py has the reading of it).

The Autorouter tab runs autoroute.py and then makes the open board match its result. A net class that the chain wrote into its own project is on no
open board yet, and its rules file beside none. In pcbnew, on a board with one net at 170 V:

  1. the plan of the takeover lists the class, and no other of the result's;
  2. the open board then holds the class at its 0.4 mm, over every other, the net alone in it, and the rules file has the rule of the pours and the one for
     two pads of a part that stand nearer to each other, each once;
  3. with "Fix DRC settings after routing" off it changes neither.

    python3 tests/gui_parity/test_high_voltage_gui.py
"""
import os
import sys
import tempfile

from under_kicad import under_kicad

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests'), HERE):
    sys.path.insert(0, _sub)

FAILS = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def rules_text(board):
    dru = os.path.splitext(board)[0] + '.kicad_dru'
    if not os.path.isfile(dru):
        return ''
    with open(dru, encoding='utf-8') as fh:
        return fh.read()


def main():
    under_kicad(__file__, 'pcbnew', missing=2)
    import pcbnew
    import high_voltage as H
    import test_high_voltage as T
    from kicad_routing_plugin.result_apply import plan_apply, run_apply
    other = {'name': 'Other', 'clearance': 0.15, 'priority': 0, 'tuning_profile': ''}
    kw = dict(classes=[other], patterns=[{'netclass': 'Other', 'pattern': 'SIG'}])
    with tempfile.TemporaryDirectory(prefix='krt-hv-') as td:
        result, given = T.crossing(td, 'result', '+170V', beside=0.3, **kw), T.crossing(td, 'open', '+170V', beside=0.3)
        H.declare(result, T.classes_of(result)[0])
        for fix in (False, True):
            board = pcbnew.LoadBoard(given)
            plan = plan_apply(board, result, pcbnew, zones=False, fix_drc=fix)
            check('the plan names the class of the voltage and no other', [r['name'] for r, _what in plan.classes] == [T.CLASS], plan.classes)
            run_apply(board, plan, pcbnew)
            ns, text = board.GetDesignSettings().m_NetSettings, rules_text(given)
            if not fix:
                check('the box off: no class, no rule', not ns.HasNetclass(T.CLASS) and not text, text)
                continue
            nc = ns.GetNetClassByName(T.CLASS)
            check('the class at 0.4 mm, over every other', ns.HasNetclass(T.CLASS) and nc.GetClearance() == 400000 and nc.GetPriority() < 0, ns.HasNetclass(T.CLASS))
            check('the net in it, and no other', T.CLASS in ns.GetEffectiveNetClass('+170V').GetName() and T.CLASS not in ns.GetEffectiveNetClass('SIG').GetName(),
                  ns.GetEffectiveNetClass('+170V').GetName())
            H.carry_rules(result, given)
            check("the rule of the pours and that of the part's own pads, each once, as the result has them",
                  rules_text(given) == rules_text(result) and text.count('(rule ') == 2 and 'pours off' in text and 'pads of U7' in text, text)
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: the open board takes the class and the rule over')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
