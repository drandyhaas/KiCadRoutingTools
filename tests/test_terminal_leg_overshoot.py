#!/usr/bin/env python3
"""#2228: a terminal leg that runs through its off-grid terminal ends there,
instead of overshooting to the grid cell and laying a stub straight back.

route.py routes on the grid and joins an off-grid pad centre with a short stub
from the grid cell the path ends on. When the pad centre lies ON the path's
last leg, short of that cell, the leg overshoots the centre and the stub runs
back along the leg: a 10-20 um segment folded over the track (a backtrack in a
track audit, a "covered" segment in a redundancy count). On watchy (--grid-step
0.05) /32K_N comes out as 4 segments, 2 of them such stubs: C18.1's centre
(78.91, 86.24) lies on the diagonal from the grid cell (78.9, 86.25), and Y1.2's
(80.24, 86.1) on the leg into (80.25, 86.1).

  1. that path through _path_to_segments_vias: 2 segments, ending on the two
     pad centres (main: 4, with the two stubs)
  2. control: a terminal OFF the leg's line still gets its stub
  3. control: a terminal on the line but PAST the grid cell (the leg stops
     short of it) still gets its stub, which carries straight on
  4. end to end: route.py on watchy --nets /32K_N writes 2 segments, and no
     segment end folds back over its neighbour
  5. the plane taps' own builder (route_planes._path_to_segments, used by the
     plane finalize's pad taps): a pad centre on the last grid step ends the
     tap there; control: one off the line keeps its stub

    python3 tests/test_terminal_leg_overshoot.py
"""
import math
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig, GridCoord  # noqa: E402
from single_ended_routing import _path_to_segments_vias  # noqa: E402

FAILS = []
C18 = (78.91, 86.24)
Y1 = (80.24, 86.1)
# A*'s path on the 0.05 grid: (78.9, 86.25) -> (79.05, 86.1) -> (80.25, 86.1)
PATH = [(1578, 1725, 0), (1581, 1722, 0), (1605, 1722, 0)]
GRID0 = (78.9, 86.25)

BOARD = """(kicad_pcb (version 20240108) (generator test)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "") (net 1 "N")
  (gr_rect (start 75 83) (end 84 90) (layer "Edge.Cuts") (width 0.1))
  (footprint "t:C" (at %s %s) (layer "F.Cu") (property "Reference" "C18")
    (pad "1" smd rect (at 0 0) (size 0.56 0.62) (layers "F.Cu") (net 1 "N")))
  (footprint "t:Y" (at %s %s) (layer "F.Cu") (property "Reference" "Y1")
    (pad "2" smd rect (at 0 0) (size 0.6 1.1) (layers "F.Cu") (net 1 "N")))
)
"""


def check(cond, msg):
    print(('  ok   ' if cond else '  FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def emit(start, end):
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(BOARD % (*start, *end))
        pcb = parse_kicad_pcb(path)
    cfg = GridRouteConfig(track_width=0.2, clearance=0.2, grid_step=0.05,
                          via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'])
    segs, _ = _path_to_segments_vias(PATH, GridCoord(0.05), ['F.Cu', 'B.Cu'], 1,
                                     cfg, (*start, 'F.Cu'), (*end, 'F.Cu'),
                                     None, pcb)
    return [((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in segs]


def near(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1]) < 1e-6


def folds(chain):
    """Joints where the track turns back on itself (more than 90 degrees)."""
    out = []
    for (a, b), (c, d) in zip(chain, chain[1:]):
        if not near(b, c):
            continue
        u = (b[0] - a[0], b[1] - a[1])
        v = (d[0] - c[0], d[1] - c[1])
        if u[0] * v[0] + u[1] * v[1] < 0:
            out.append(b)
    return out


def main():
    print('1. the leg runs through both pad centres')
    segs = emit(C18, Y1)
    check(len(segs) == 2, f'2 segments (got {len(segs)}: {segs})')
    check(near(segs[0][0], C18) and near(segs[-1][1], Y1),
          'the track ends on the two pad centres')
    check(not folds(segs), f'no fold-back (at {folds(segs)})')

    print('2. control: a start terminal off the leg line')
    off = (78.92, 86.25)
    segs = emit(off, Y1)
    check(near(segs[0][0], off) and near(segs[0][1], GRID0),
          f'the start stub to the grid cell is kept (got {segs[:2]})')

    print('3. control: a start terminal past the grid cell, on the line')
    past = (78.89, 86.26)
    segs = emit(past, Y1)
    check(near(segs[0][0], past) and near(segs[0][1], GRID0)
          and GRID0 not in folds(segs[:2]),
          f'the start stub is kept and carries straight on (got {segs[:2]})')

    print('4. end to end: route.py on watchy --nets /32K_N')
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, 'out.kicad_pcb')
        r = subprocess.run(
            [sys.executable, os.path.join(ROOT, 'py_router', 'route.py'),
             os.path.join(ROOT, 'kicad_files', 'watchy.kicad_pcb'), out,
             '--nets', '/32K_N', '--no-bga-zones', '--clearance', '0.2',
             '--track-width', '0.2', '--via-size', '0.6', '--via-drill', '0.3',
             '--grid-step', '0.05', '--escalation', 'off',
             '--same-net-pad-clearance', '0.15'],
            capture_output=True, text=True, timeout=600)
        check(r.returncode == 0, f'route.py exit {r.returncode}')
        segs = []
        if os.path.exists(out):
            for m in re.finditer(r'\(segment\s+\(start ([-\d.]+) ([-\d.]+)\)\s+'
                                 r'\(end ([-\d.]+) ([-\d.]+)\)', open(out).read()):
                x1, y1, x2, y2 = map(float, m.groups())
                segs.append(((x1, y1), (x2, y2)))
        check(len(segs) == 2, f'/32K_N: 2 segments (got {len(segs)})')
        ends = {}
        for a, b in segs:
            for p in (a, b):
                ends.setdefault((round(p[0], 4), round(p[1], 4)), []).append((a, b))
        bad = []
        for p, ss in ends.items():
            if len(ss) == 2:
                (a, b), (c, d) = ss
                u = (b[0] - a[0], b[1] - a[1]) if near(b, p) else (a[0] - b[0], a[1] - b[1])
                v = (d[0] - c[0], d[1] - c[1]) if near(c, p) else (c[0] - d[0], c[1] - d[1])
                if u[0] * v[0] + u[1] * v[1] < 0:
                    bad.append(p)
        check(not bad, f'no fold-back (at {bad})')

    print('5. route_planes._path_to_segments (plane pad taps)')
    from types import SimpleNamespace
    from route_planes import _path_to_segments
    cfg = GridRouteConfig(track_width=0.2, clearance=0.2, grid_step=0.05,
                          via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'])
    tap = [(100, 100, 0), (100, 101, 0), (100, 102, 0)]  # (5,5) -> (5,5.1)
    def tap_segs(px, py):
        pad = SimpleNamespace(global_x=px, global_y=py)
        return [(s['start'], s['end']) for s in
                _path_to_segments(tap, (5.0, 5.0), pad, 'F.Cu', 1, cfg, GridCoord(0.05))]
    segs = tap_segs(5.0, 5.08)
    check(len(segs) == 2 and near(segs[-1][1], (5.0, 5.08)) and not folds(segs),
          f'the tap ends on the pad centre, no stub back (got {segs})')
    segs = tap_segs(5.02, 5.1)
    check(len(segs) == 3 and near(segs[-1][1], (5.02, 5.1)),
          f'control: an off-line centre keeps its stub (got {segs})')

    if FAILS:
        print(f'\nFAILED ({len(FAILS)})')
        sys.exit(1)
    print('\nPASS')


if __name__ == '__main__':
    main()
