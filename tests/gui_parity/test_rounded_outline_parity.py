#!/usr/bin/env python3
"""Parity gate: both parse paths read a rectangle with rounded corners on
Edge.Cuts alike, and as KiCad does.

KiCad 10 draws a board with rounded corners, or a window with round ends, as one
rectangle with a corner radius. The text parser reads `(radius r)`
(`kicad_parser._rect_to_segments`), the live path asks the shape for it, and the
two used to agree on the plain rectangle, 0.41 r past the edge at every corner.
On outlines and windows, on the board and in a part turned, tilted and on the
back:

  1. the two read the same bounds and the same rings, to 10 nm. In a TILTED part
     KiCad turns the shape into a polygon of its own as it loads it, so there
     the live path has KiCad's chords and the two agree to those;
  2. both lie on KiCad's own outline, to the chord errors of both;
  3. KiCad's DRC names a track that the plain rectangle would have on the board.

tests/test_rounded_outline.py holds the file's side without pcbnew. Needs
pcbnew; re-execs into KiCad's python automatically. Exits 2 when no pcbnew python
is found, because a gate that exits 0 without running reads as a pass, and 77 in
KiCad 9, which has no such shape.

    python3 -X utf8 tests/gui_parity/test_rounded_outline_parity.py
"""
import contextlib
import io
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(TESTS), 'py_router'))
sys.path.insert(0, TESTS)

from test_rounded_outline import H, R, W, board, part, rect  # noqa: E402

TOL = 1e-5              # mm: ten of pcbnew's nanometres
KICAD_CHORD = 0.001     # mm: the sag of the arcs in the outline KiCad hands out, as measured
failures = []


def reexec_into_kicad():
    from kicad_locate import kicad_python_candidates
    for py in kicad_python_candidates():
        if py == sys.executable or not os.path.exists(py):
            continue
        if subprocess.run([py, '-c', 'import pcbnew'], capture_output=True).returncode == 0:
            sys.exit(subprocess.run([py, '-X', 'utf8', os.path.abspath(__file__)]).returncode)
    print('NOT RUN: no python with pcbnew found')
    sys.exit(2)


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail != '' else ''}")
    if not ok:
        failures.append(label)


def apart(ring, other):
    """How far the points of `ring` lie from the line of `other` at most."""
    def off(p):
        best = 9e9
        for a, b in zip(other, other[1:] + other[:1]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            n = dx * dx + dy * dy
            k = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
            best = min(best, math.hypot(p[0] - a[0] - k * dx, p[1] - a[1] - k * dy))
        return best
    return max(off(p) for p in ring)


def between(rings, others):
    """The same for two sets of rings, both ways, each ring with its nearest."""
    if len(rings) != len(others) or not rings:
        return 9e9
    return max(max(min(apart(r, o) for o in others) for r in rings),
               max(min(apart(o, r) for r in rings) for o in others))


def kicad_rings(live, pcbnew):
    poly = pcbnew.SHAPE_POLY_SET()
    if not live.GetBoardPolygonOutlines(poly, True):
        return []
    chains = [c for i in range(poly.OutlineCount())
              for c in [poly.Outline(i)] + [poly.Hole(i, k) for k in range(poly.HoleCount(i))]]
    return [[(c.CPoint(k).x / 1e6, c.CPoint(k).y / 1e6) for k in range(c.PointCount())] for c in chains]


def drc(path, tmp):
    """The kinds of KiCad's findings on `path`, None without a kicad-cli."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli()
    if not cli:
        return None
    out = os.path.join(tmp, 'drc.json')
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', out, path], capture_output=True)
    with open(out, encoding='utf-8') as f:
        return [v['type'] for v in json.load(f)['violations']]


def main():
    try:
        import pcbnew
    except ImportError:
        reexec_into_kicad()
    if not hasattr(pcbnew.PCB_SHAPE, 'GetCornerRadius'):
        print(f'SKIP: KiCad {pcbnew.GetBuildVersion()} has no rounded rectangles')
        return 77
    from kicad_parser import EDGE_CHORD_EPS, build_pcb_data_from_board, parse_kicad_pcb
    sharp, window = rect(0, 0, W, H), rect(-5, -3, 5, 3, 2, 'fp')
    boards = {
        'an outline': rect(0, 0, W, H, R),
        'its end before its start': rect(W, H, 0, 0, R),
        'a radius over half the shorter side': rect(0, 0, W, H, 20),
        'a window': sharp + rect(15, 12, 25, 18, 2),
        'a window with round ends': sharp + rect(15, 12, 25, 16, 2),
        'both': rect(0, 0, W, H, R) + rect(15, 12, 25, 18, 2),
        'a sharp outline and a sharp window': sharp + rect(15, 12, 25, 18),
    }
    boards.update({f'a window in a part turned {a}': sharp + part(window, a) for a in (0, 90, 180, 270)})
    boards['a window in a part on the back'] = sharp + part(window, 90, 'B')
    boards['an outline in a part'] = part(rect(-W / 2, -H / 2, W / 2, H / 2, R, 'fp'))
    tilted = {f'a window in a part tilted {a}': sharp + part(window, a) for a in (45, 30)}
    tilted['an outline in a tilted part'] = part(rect(-10, -8, 10, 8, 4, 'fp'), 45)
    tmp = tempfile.mkdtemp(prefix='rounded_parity_')
    try:
        for name, body in {**boards, **tilted}.items():
            path = board(tmp, 'b', body)
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                text = parse_kicad_pcb(path).board_info
                loaded = pcbnew.LoadBoard(path)
                live = build_pcb_data_from_board(loaded).board_info
            chords = KICAD_CHORD + EDGE_CHORD_EPS
            tol = TOL if name in boards else chords
            d = max(abs(a - b) for a, b in zip(text.board_bounds, live.board_bounds))
            check(f'{name}: the same bounds', d <= tol, f'{d * 1e3:.4f} um')
            t, l = (list(i.board_outlines) + list(i.board_cutouts) for i in (text, live))
            if not t and not l:
                check('...and both a plain rectangle', name.startswith('a sharp'))
                continue
            d = between(t, l)
            check('...and the same rings', d <= tol and len(text.board_cutouts) == len(live.board_cutouts),
                  f'{d * 1e3:.4f} um')
            k = kicad_rings(loaded, pcbnew)
            d = max(between(q, k) for q in (t, l))
            check("...which lie on KiCad's own", d <= chords, f'{d * 1e3:.3f} um')
        track = '(segment (start 0.8 0.8) (end 20 0.8) (width 0.25) (layer "F.Cu") (net 1))\n'
        kinds = {r: drc(board(tmp, f'drc{r}', rect(0, 0, W, H, r) + track), tmp) for r in (None, R)}
        if None in kinds.values():
            check("KiCad's DRC was asked", False, 'no kicad-cli found')
        else:
            check("KiCad's DRC names the track in the corner, and only where the corner is cut off",
                  'copper_edge_clearance' in kinds[R] and 'copper_edge_clearance' not in kinds[None], kinds)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('FAILED: ' + ', '.join(failures) if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
