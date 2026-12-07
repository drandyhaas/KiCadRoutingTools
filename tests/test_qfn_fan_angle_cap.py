#!/usr/bin/env python3
"""qfn_fanout's fan angle cap and grid tips.

A fan leaning at angle a passes its neighbour's straight escape at
pitch * cos(a), so where a 45-degree fan would come inside track width plus
clearance the fan is capped (`geometry.fan_angle_tan`) and its tip lands on
the grid point nearest the ideal end that it reaches without leaning past the
cap (`geometry._lattice_tip`). Checks:

1. fan_angle_tan: 45 deg (1.0) where the pitch allows it; 29 deg at 0.4 mm
   pitch with 0.2 mm track and 0.15 mm clearance; 0 when only straight
   escapes fit.
2. _lattice_tip against a brute-force search over random corners and ideal
   ends: on the grid, past the corner, on the fan's side, within the cap, and
   no qualifying grid point nearer the ideal end.
3. End to end on haasoscope U2 (QFN, 0.4 mm pitch, pins on the 0.1 mm grid),
   0.2 mm track, 0.15 mm clearance: the run says the fan is capped and
   escapes every pad; JSON_SUMMARY.off_grid_ends is empty at --grid-step 0.1
   and, at 0.2 (the pins sit on odd 0.1 mm steps), names the escapes that
   could not reach a 0.2 mm line; with a 0.1 mm track the cap is off and not
   reported.

    python3 tests/test_qfn_fan_angle_cap.py
"""
import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from qfn_fanout.geometry import _lattice_tip, fan_angle_tan  # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'haasoscope_pro_max_test.kicad_pcb')


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def test_cap():
    print("fan_angle_tan")
    check("0.5 mm pitch, 0.1 + 0.1: a full 45 deg fan", fan_angle_tan(0.5, 0.2) == 1.0)
    t = fan_angle_tan(0.4, 0.35)
    check("0.4 mm pitch, 0.2 + 0.15: capped at 29 deg",
          abs(math.degrees(math.atan(t)) - 28.955) < 0.01,
          f"{math.degrees(math.atan(t)):.3f} deg")
    check("the capped fan clears the neighbour's bend exactly",
          abs(0.4 * math.cos(math.atan(t)) - 0.35) < 1e-9)
    check("pitch no wider than the need: straight only", fan_angle_tan(0.4, 0.4) == 0.0)


def on_grid(v, g):
    return abs(v / g - round(v / g)) < 1e-6


def test_lattice_tip():
    print("_lattice_tip")
    rnd = random.Random(3)
    bad = []
    n = 0
    for _ in range(3000):
        g = rnd.choice((0.05, 0.1, 0.2))
        mt = rnd.choice((0.3, 0.553, 0.9))
        ang = rnd.choice((0.0, 90.0, 180.0, 270.0))
        esc = (round(math.cos(math.radians(ang)), 9), round(math.sin(math.radians(ang)), 9))
        side = rnd.choice((1.0, -1.0))
        fan = (-esc[1] * side, esc[0] * side)
        c = (rnd.uniform(-5, 5), rnd.uniform(-5, 5))
        d0 = rnd.uniform(0, 1.0)
        lat0 = rnd.uniform(0, d0 * mt)
        ideal = (c[0] + esc[0] * d0 + fan[0] * lat0, c[1] + esc[1] * d0 + fan[1] * lat0)
        q = _lattice_tip(c, ideal, esc, fan, g, mt)
        if q is None:
            continue
        n += 1

        def ok(p):
            d = (p[0] - c[0]) * esc[0] + (p[1] - c[1]) * esc[1]
            lat = (p[0] - c[0]) * fan[0] + (p[1] - c[1]) * fan[1]
            return d >= -1e-9 and lat >= -1e-9 and lat <= max(d, 0) * mt + 1e-9
        dq = math.hypot(q[0] - ideal[0], q[1] - ideal[1])
        nearer = [(gx * g, gy * g)
                  for gx in range(round(ideal[0] / g) - 3, round(ideal[0] / g) + 4)
                  for gy in range(round(ideal[1] / g) - 3, round(ideal[1] / g) + 4)
                  if ok((gx * g, gy * g))
                  and math.hypot(gx * g - ideal[0], gy * g - ideal[1]) < dq - 1e-9]
        if not (on_grid(q[0], g) and on_grid(q[1], g) and ok(q)) or nearer:
            bad.append((c, ideal, q))
    check("every pick is on the grid, past the corner, on the fan's side, within the cap,"
          " and nearest the ideal end", not bad and n > 2000, f"{len(bad)} of {n} bad")


def fanout(grid, width):
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, 'out.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'),
                            BOARD, '--component', 'U2', '--output', out, '--width', str(width),
                            '--clearance', '0.15', '--grid-step', str(grid),
                            # a via the 0.4 mm pitch takes between two escapes, so
                            # the fan under test is the capped one and not the
                            # fan whose tips stand a via's width apart
                            '--via-size', '0.3', '--via-drill', '0.15'],
                           capture_output=True, text=True)
    m = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    return r, (json.loads(m.group(1)) if m else None)


def test_end_to_end():
    print("end to end, haasoscope U2")
    for grid in (0.1, 0.2):
        r, s = fanout(grid, 0.2)
        check(f"grid {grid}: a summary printed", s is not None, r.stdout[-300:] if s is None else '')
        if s is None:
            continue
        check(f"grid {grid}: the fan is capped and says so", 'Fan angle capped at 29 deg' in r.stdout)
        check(f"grid {grid}: every pad escapes", s.get('failed') == 0 and s.get('escaped') == s.get('requested'),
              f"{s.get('escaped')}/{s.get('requested')}")
        og = s.get('off_grid_ends')
        if grid == 0.1:
            check("grid 0.1: every escape ends on the grid", og == [], str(og))
        else:
            # U2's pins are on the 0.1 mm grid at odd steps: a straight escape
            # that may not lean cannot reach a 0.2 mm line, and is named
            check("grid 0.2: the escapes left off it are named", bool(og) and all(
                e.startswith('U2.') for e in og), str(og))
    r, s = fanout(0.1, 0.1)
    check("0.1 mm track: no cap, none reported", s is not None and 'Fan angle capped' not in r.stdout)


def main():
    test_cap()
    test_lattice_tip()
    test_end_to_end()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: qfn fan angle cap")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
