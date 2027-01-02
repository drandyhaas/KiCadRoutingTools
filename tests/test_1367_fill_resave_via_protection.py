#!/usr/bin/env python3
"""#1367: explicit protection tokens are taken off a via one by one.

strip_via_protection_in_content removes exactly the named direct-child tokens
of the named vias, and nothing else (grow_vias.py gives a via its own spec
back by it).

    python3 tests/test_1367_fill_resave_via_protection.py
"""
import os
import re
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _d in (TESTS_DIR, ROOT, os.path.join(ROOT, 'py_router'),
           os.path.join(ROOT, 'py_tools')):
    sys.path.insert(0, _d)

failures = []


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not cond:
        failures.append(label)


VIA = """\t(via
\t\t(at {x} 77)
\t\t(size 0.6)
\t\t(drill 0.3)
\t\t(layers "F.Cu" "B.Cu")
\t\t(free yes)
\t\t(capping no)
\t\t(covering
\t\t\t(front no)
\t\t\t(back no)
\t\t)
\t\t(filling no)
\t\t(net "/N")
\t\t(uuid "{u}")
\t)
"""


def unit_checks():
    from kicad_writer import strip_via_protection_in_content

    print('1: strip_via_protection_in_content')
    text = '(kicad_pcb\n' + VIA.format(x=1, u='aaaa') + VIA.format(x=2, u='bbbb') + ')\n'
    out, n = strip_via_protection_in_content(
        text, {'aaaa': ['capping', 'covering', 'filling']})
    ok('one via edited', n == 1, str(n))
    first, second = out.split('(via', 2)[1:]
    ok('the named via loses all three tokens',
       not re.search(r'capping|covering|filling', first), first)
    ok('its other fields stay', '(free yes)' in first and '(uuid "aaaa")' in first)
    ok('the unnamed via is untouched',
       '(capping no)' in second and '(filling no)' in second and '(covering' in second, second)
    out2, n2 = strip_via_protection_in_content(text, {'bbbb': ['capping']})
    ok('only the named token goes',
       n2 == 1 and out2.count('(capping no)') == 1 and out2.count('(filling no)') == 2)


if __name__ == '__main__':
    unit_checks()
    print('FAILED: ' + '; '.join(failures) if failures else 'ALL PASS')
    sys.exit(1 if failures else 0)
