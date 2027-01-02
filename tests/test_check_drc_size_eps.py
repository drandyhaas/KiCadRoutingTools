#!/usr/bin/env python3
"""check_drc's track-width and via-size floors compare at KiCad's own unit.

KiCad stores every size as a whole number of nanometres. A track routed at
exactly its floor parses back a float rounding below it, and the width check
once compared with no tolerance, so tinytapeout_qfn's 31 tracks at a 0.0889 mm
class width graded as `track-width` violations reading "0.0889mm < min
0.0889mm (short 0.0000mm)".

Checks:
  1. a width or via size a float rounding under its floor passes;
  2. one a real 1 um under still fails, with its shortfall;
  3. a `size_margin` above that widens it.

    python3 tests/test_check_drc_size_eps.py
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from check_drc import run_drc     # noqa: E402

FLOOR = 3.5 * 0.0254          # 0.0889 mm, a 3.5 mil class width
BOARD = """(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "N")
  (segment (start 10 10) (end 14 10) (width %s) (layer "F.Cu") (net 1) (uuid "11111111-0000-4000-8000-000000000001"))
  (via (at 14 10) (size %s) (drill %s) (layers "F.Cu" "B.Cu") (net 1) (uuid "11111111-0000-4000-8000-000000000002"))
  (gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "11111111-0000-4000-8000-000000000003")))
"""


def short(width, size, drill, track, via, hole, **more):
    """{kind: shortfall} of a track and a via of these sizes held to these floors"""
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(BOARD % (width, size, drill))
        return {v['type']: v['shortfall_mm'] for v in run_drc(
            path, 0.1, min_track_width=track, min_via_diameter=via, min_via_drill=hole, quiet=True, print_summary=False, **more)
            if v['type'] in ('track-width', 'via-size', 'via-drill-size')}


def main():
    assert FLOOR != 0.0889 and abs(FLOOR - 0.0889) < 1e-9, FLOOR
    got = short(0.0889, 0.45, 0.2, FLOOR, 0.45 + 1e-12, 0.2 + 1e-12)
    assert got == {}, got
    print('  PASS: a track and a via at their floors pass')
    got = short(0.0879, 0.45, 0.2, FLOOR, 0.451, 0.201)
    assert set(got) == {'track-width', 'via-size', 'via-drill-size'} and all(abs(v - 0.001) < 1e-9 for v in got.values()), got
    print('  PASS: 1 um under fails, by 1 um')
    got = short(0.0879, 0.45, 0.2, FLOOR, 0.451, 0.201, size_margin=0.002)
    assert got == {}, got
    print('  PASS: a margin widens it')
    print('test_check_drc_size_eps: all passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
