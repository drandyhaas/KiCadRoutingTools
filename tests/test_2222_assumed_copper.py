#!/usr/bin/env python3
"""Where a board states no copper weight, what is computed from it says so.

Power widths, their currents and the resistance of a plane were for 1 oz copper
whether the board said so or not, and nothing told the two apart. The outer
copper of a board is 1 oz at any fab unless it is ordered otherwise; inner
copper is often half that, and then carries about 40% less.

  1. the one reader: stated, or assumed and by which layers;
  2. route.py with power widths: a warning, once, that names the inner layers
     whose copper is assumed; none where the board states them, none on a board
     with outer layers alone;
  3. its report: "assumed" where it is, and the current left at 0.5 oz;
  4. the planes' report, the drop analysis and the widths for a current.

    python3 tests/test_2222_assumed_copper.py
"""
import contextlib
import io
import json
import os
import re
import sys
import tempfile
import warnings

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

import plane_resistance as pr  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import check, evidence  # noqa: E402

FAILS = []
IPC = lambda mm, oz: 0.048 * 10 ** 0.44 * (mm * oz * 0.035 * (1000 / 25.4) ** 2) ** 0.725     # noqa: E731


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def board(td, name, layers=4, copper=None):
    """Two drilled pads of +5V and two of GND, 20 mm apart. `copper`: {layer: mm} of a stackup, None for no stackup"""
    path = os.path.join(td, name + '.kicad_pcb')
    cu = ['F.Cu'] + [f'In{i + 1}.Cu' for i in range(layers - 2)] + ['B.Cu']
    stack = ''
    if copper is not None:
        rows = ''.join(f'      (layer "{l}" (type "copper") (thickness {copper.get(l, 0)}))\n'
                       + (f'      (layer "dielectric {i + 1}" (type "core") (thickness 0.4) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))\n'
                          if i < len(cu) - 1 else '') for i, l in enumerate(cu))
        stack = f'    (stackup\n{rows}    )\n'
    table = ''.join(f'    ({i * 2} "{l}" signal)\n' for i, l in enumerate(cu))
    pad = lambda n, x, y, net, nm: (f'  (footprint "t:P" (layer "F.Cu") (at {x} {y})\n    (property "Reference" "{n}" (at 0 0) (layer "F.SilkS"))\n'      # noqa: E731
                                    f'    (pad "1" thru_hole circle (at 0 0) (size 2 2) (drill 1) (layers "*.Cu") (net {net} "{nm}")))\n')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n  (layers\n' + table
                 + f'    (25 "Edge.Cuts" user)\n  )\n  (setup\n{stack}    (pad_to_mask_clearance 0)\n  )\n  (net 0 "")\n  (net 1 "+5V")\n  (net 2 "GND")\n'
                 + pad('J1', 5, 5, 1, '+5V') + pad('J2', 25, 5, 1, '+5V') + pad('J3', 5, 12, 2, 'GND') + pad('J4', 25, 12, 2, 'GND')
                 + '  (gr_rect (start 0 0) (end 30 17) (layer "Edge.Cuts") (stroke (width 0.05) (type default)))\n)\n')
    return path


def run(path, script, *args):
    out = path[:-10] + '_out.kicad_pcb'
    r = check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', script), path, out, *args], accept=True, timeout=300)
    text = (r.stdout or '') + (r.stderr or '')
    return text, json.loads(re.findall(r'^JSON_SUMMARY: (.*)$', text, re.M)[0]), evidence(out)


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


ROUTE = ('--nets', '+5V', '--track-width', '0.2', '--power-nets', '+5V', '--power-nets-widths', '1.0')


def main():
    with tempfile.TemporaryDirectory() as td:
        print('1. the reader')
        no, half = board(td, 'no'), board(td, 'half', copper={'F.Cu': 0.035, 'In1.Cu': 0.0175, 'In2.Cu': 0.0175, 'B.Cu': 0.035})
        some, two = board(td, 'some', copper={'F.Cu': 0.035, 'In1.Cu': 0.035, 'B.Cu': 0.035}), board(td, 'two', layers=2)
        cu = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
        ok([pr.assumed_copper_layers(parse(p), cu) for p in (no, half, some)] == [cu, [], ['In2.Cu']]
           and pr.stackup_copper_oz(parse(no), 'In1.Cu') == 1.0 and abs(pr.stackup_copper_oz(parse(half), 'In1.Cu') - 0.5) < 1e-9,
           'a layer the stackup states, one it leaves out, a board without a stackup')

        print('2. and 3. the route step')
        text, j, _ = run(no, 'route.py', *ROUTE, '--layers', 'In1.Cu')
        warned = re.findall(r'^WARNING: the board states no copper weight for (.*?): .*0\.5 oz.*40% less.*$', text, re.M)
        ok(warned == ['In1.Cu'], f'one warning, for the inner layer the step may use: {warned}')
        row = next(r for r in j['power_trace_ampacity'] if r['net'] == '+5V')
        ok(row['copper_oz'] == 1.0 and row['copper_oz_assumed'] is True and abs(row['max_current_ipc2152_a'] - IPC(1.0, 1.0)) < 0.006
           and abs(row['max_current_thin_inner_a'] - IPC(1.0, 0.5)) < 0.006, f'the row says what is assumed, and what is left at 0.5 oz: {row}')
        line = next(l for l in text.splitlines() if l.startswith('  +5V: '))
        ok('(1 oz copper assumed, ' in line and f'; {IPC(1.0, 0.5):.2f}A if the inner copper is 0.5 oz' in line, f'and so does the line: {line.strip()}')
        text, j, _ = run(half, 'route.py', *ROUTE, '--layers', 'In1.Cu')
        row = next(r for r in j['power_trace_ampacity'] if r['net'] == '+5V')
        ok('states no copper weight' not in text and 'assumed' not in next(l for l in text.splitlines() if l.startswith('  +5V: '))
           and row['copper_oz_assumed'] is False and 'max_current_thin_inner_a' not in row and abs(row['max_current_ipc2152_a'] - IPC(1.0, 0.5)) < 0.006,
           f'a board that states its copper: no warning, the current at that copper: {row["max_current_ipc2152_a"]} A at {row["copper_oz"]} oz')
        text, j, _ = run(two, 'route.py', *ROUTE)
        row = next(r for r in j['power_trace_ampacity'] if r['net'] == '+5V')
        ok('states no copper weight' not in text and row['copper_oz_assumed'] is True and 'max_current_thin_inner_a' not in row,
           'a board with outer layers alone: no warning, the report says assumed')
        text, _j, _ = run(no, 'route.py', '--nets', '+5V', '--track-width', '0.2')
        ok('states no copper weight' not in text, 'no power width given: no warning')

        print('4. the others')
        text, j, _ = run(no, 'route_planes.py', '--nets', 'GND', '--plane-layers', 'In1.Cu')
        ok(text.count('WARNING: the board states no copper weight for In1.Cu') == 1 and 'Plane Resistance Analysis (1 oz copper assumed,' in text
           and [r['copper_oz_assumed'] for r in j['plane_resistance']] == [True], 'the planes\' report')
        text, j, _ = run(half, 'route_planes.py', '--nets', 'GND', '--plane-layers', 'In1.Cu')
        ok('states no copper weight' not in text and 'Plane Resistance Analysis (0.5 oz copper,' in text
           and [r['copper_oz_assumed'] for r in j['plane_resistance']] == [False], '...on a board that states its copper')
        import power_drop
        from kicad_parser import Segment
        pcb = parse(no)
        pcb.segments = [Segment(5, 5, 25, 5, 1.0, 'In1.Cu', 1)]
        note = [n for n in power_drop.solve_net(pcb, 1, ['J1.1'], {'J2.1': 1.0})['not_modelled'] if n.startswith('copper weight')]
        ok(len(note) == 1 and 'none for In1.Cu, taken as 1 oz' in note[0] and '0.5 oz' in note[0], f'the drop along a net: {note}')
        pcb = parse(half)
        pcb.segments = [Segment(5, 5, 25, 5, 1.0, 'In1.Cu', 1)]
        ok(not power_drop.solve_net(pcb, 1, ['J1.1'], {'J2.1': 1.0})['not_modelled'], '...on a board that states its copper')
        from power_paths import get_power_net_recommendations
        for path, want in ((no, 1), (half, 0), (two, 0)):
            with warnings.catch_warnings(record=True) as got:
                warnings.simplefilter('always')
                get_power_net_recommendations(parse(path), {}, [])
            ok(sum('states no copper weight' in str(w.message) for w in got) == want, f'the widths for a current: {want} warning(s) on {os.path.basename(path)}')
    print('\nALL PASS' if not FAILS else f'\nFAILED: {len(FAILS)}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
