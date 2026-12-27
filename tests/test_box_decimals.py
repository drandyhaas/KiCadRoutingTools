#!/usr/bin/env python3
"""The plugin's number boxes hold a size of copper as the command line is given it: wx rounds what a box is set to, to the
decimals the box has, and with two of them a pair's gap of 0.127 mm (5 mil) was routed at 0.13. Sizes in inches need four."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

import routing_defaults as RD                                   # noqa: E402

SIZES = ('track_width', 'clearance', 'via_size', 'via_drill', 'grid_step', 'diff_pair_width', 'diff_pair_gap', 'plane_min_thickness')
FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    FAILS.extend([] if ok else [what])


def main():
    for name in SIZES:
        digits = RD.PARAM_RANGES[name]['digits']
        lost = [v for v in (0.0762, 0.1016, 0.127, 0.1524, 0.2032) if abs(round(v, digits) - v) > 1e-9]
        expect(not lost, f'{name}: 3, 4, 5, 6 and 8 mil stay what they are ({digits} decimals, rounded: {lost})')
    print(f'FAIL: {len(FAILS)}' if FAILS else 'PASS: box decimals')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
