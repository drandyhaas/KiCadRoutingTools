#!/usr/bin/env python3
"""The widths that docs/power-nets.md recommends for a current are those the tools ask for (power_paths.current_to_width_mm). The table told half of them:
0.50 mm for 500 mA to 1 A, where autoroute.py and the skill ask 1.0.

    python3 tests/test_the_width_table_told.py
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from power_paths import current_to_width_mm                              # noqa: E402


def milliamperes(text):
    """'500mA' or '2A' or '1' (of the unit that follows it in its row)"""
    m = re.fullmatch(r'([\d.]+)(mA|A)', text)
    return float(m[1]) * (1000 if m[2] == 'A' else 1)


def main():
    rows, wrong = [], []
    for line in open(os.path.join(ROOT, 'docs', 'power-nets.md'), encoding='utf-8'):
        m = re.match(r'\| *(<|>)?([\d.]+(?:mA|A)?)(?:-([\d.]+(?:mA|A)))? *\|.*\| *([\d.]+)mm[^|]*\|\s*$', line)
        if not m:
            continue
        unit = re.search(r'mA|A', m[3] or m[2])[0]
        low = milliamperes(m[2] if re.search('A', m[2]) else m[2] + unit)
        at = {'<': [low / 2, low - 1], '>': [low, 2 * low]}.get(m[1]) or [low, milliamperes(m[3]) - 1]
        rows.append(line.strip())
        wrong += [(line.split('|')[1].strip(), ma, float(m[4]), current_to_width_mm(ma)) for ma in at if abs(current_to_width_mm(ma) - float(m[4])) > 1e-9]
    ok = len(rows) == 7 and not wrong
    print(('PASS' if ok else 'FAIL') + f': {len(rows)} rows of the table' + (f'; told and asked: {wrong}' if wrong else ' tell what the tools ask'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
