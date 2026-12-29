#!/usr/bin/env python3
"""A board drawn as ONE rectangle with rounded corners keeps its corners.

KiCad 10 writes such an outline as `(gr_rect (start ..) (end ..) (radius r) ..)`
on Edge.Cuts, and a window or slot of that shape the same way, on the board or
in a part. The radius was read by nobody: the outline came out as the plain
rectangle, 0.41 r past the real edge at every corner. The router took the
cut-off corner for board, check_drc passed the copper there (KiCad names it,
copper_edge_clearance), and a part could be set into it.

  A. the ring has the area KiCad's has (the rectangle less (4 - pi) r2, to the
     chord error every arc is read at) whichever two corners the file names, a
     radius over half the shorter side counts as that half, and the bounds stay
     the rectangle's;
  B. a window keeps its corners too, on the board and in a part, turned by any
     angle and on the back; the bounds of a board drawn in a tilted part reach
     to its arcs, not to corners it has not got;
  C. a rectangle without a radius is read as it was: no ring, bounds only;
  D. check_drc names a track in the cut-off corner, and passes the one that
     keeps its distance inside;
  E. route.py joins a net round the corner without going off the board;
  F. a part is not set into the corner.

The plugin's reading of the same shapes, against this one and against KiCad's
own outline: tests/gui_parity/test_rounded_outline_parity.py.

    python3 tests/test_rounded_outline.py
"""
import contextlib
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

import kicad_parser as kp  # noqa: E402
from run_utils import evidence  # noqa: E402

RUN_ALL_TIMEOUT = 300
W, H, R = 40.0, 30.0, 10.0
EDGE = 0.3
FAILURES = []

HEAD = '''(kicad_pcb (version 20260101) (generator "pcbnew") (generator_version "10.0")
(general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user)
 (5 "F.SilkS" user) (25 "Edge.Cuts" user) (31 "F.CrtYd" user))
(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B")
'''


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail != '' else ''}")
    if not ok:
        FAILURES.append(label)


def rect(x1, y1, x2, y2, r=None, tok='gr'):
    radius = f'(radius {r}) ' if r is not None else ''
    return (f'({tok}_rect (start {x1} {y1}) (end {x2} {y2}) {radius}'
            f'(stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))\n')


def part(shapes, rot=0, side='F', ref='J1', x=20, y=15):
    return (f'(footprint "part" (layer "{side}.Cu") (at {x} {y} {rot})\n'
            f'(property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS")'
            f' (effects (font (size 1 1) (thickness 0.15))))\n{shapes})\n')


def pad(ref, x, y, size, net, through=False):
    kind = 'thru_hole rect' if through else 'smd rect'
    layers = '(drill 1) (layers "*.Cu" "*.Mask")' if through else '(layers "F.Cu" "F.Mask")'
    s = size / 2 + 0.2
    return part(f'(fp_rect (start {-s} {-s}) (end {s} {s}) (stroke (width 0.05) (type default))'
                f' (fill no) (layer "F.CrtYd"))\n(pad "1" {kind} (at 0 0) (size {size} {size})'
                f' {layers} (net {net} "{" AB"[net]}"))', ref=ref, x=x, y=y)


def board(tmp, name, body):
    path = os.path.join(tmp, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(HEAD + body + ')\n')
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return kp.parse_kicad_pcb(path).board_info


def area(ring):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))) / 2


def cut_off(r):
    """What the four corners of radius `r` take from the square ones."""
    return (4 - math.pi) * r * r


def chord_error(r):
    """The four arcs are a circle of radius `r`; its chords lie inside it by at
    most the sag every arc of the outline is read at."""
    return 2 * math.pi * r * kp.EDGE_CHORD_EPS


def off_the_board(x, y, margin=0.0):
    """How far (x, y) lies nearer to the rounded edge than `margin`, or past it."""
    dx, dy = min(x, W - x), min(y, H - y)
    inside = R - math.hypot(R - dx, R - dy) if dx < R and dy < R else min(dx, dy)
    return max(0.0, margin - inside)


def tool(*argv):
    r = subprocess.run([sys.executable, *(os.path.join(ROOT, argv[0]), *argv[1:])],
                       capture_output=True, text=True, timeout=200)
    if 'Traceback' in r.stderr:
        raise SystemExit(f'BROKEN TEST: {argv[0]}: {r.stderr[-1500:]}')
    return r


def test_the_outline(tmp):
    print('A. the outline')
    for label, ends, r, want in (
            ('two opposite corners', (0, 0, W, H), R, R), ('the end before the start', (W, H, 0, 0), R, R),
            ('the other two corners', (W, 0, 0, H), R, R),
            ('a radius over half the shorter side', (0, 0, W, H), 20, H / 2)):
        i = read(board(tmp, 'a', rect(*ends, r)))
        rings = i.board_outlines
        check(f'{label}: one ring', len(rings) == 1 and not i.board_cutouts, len(rings))
        if len(rings) == 1:
            miss = area(rings[0]) - (W * H - cut_off(want))
            check(f'{label}: its area', -chord_error(want) <= miss <= 1e-6, f'{miss:.6f} mm2')
        check(f'{label}: the bounds', all(abs(a - b) < 1e-9 for a, b in zip(i.board_bounds, (0, 0, W, H))),
              i.board_bounds)


def test_windows(tmp):
    print('B. windows, and an outline in a part')
    sharp = rect(0, 0, W, H)
    rows = [('on the board', sharp + rect(15, 12, 25, 18, 2))]
    rows += [(f'in a part turned {a}', sharp + part(rect(-5, -3, 5, 3, 2, 'fp'), a)) for a in (0, 90, 45, 30)]
    rows += [('in a part on the back', sharp + part(rect(-5, -3, 5, 3, 2, 'fp'), 90, 'B'))]
    for label, body in rows:
        i = read(board(tmp, 'b', body))
        check(f'{label}: one cut-out', len(i.board_cutouts) == 1, len(i.board_cutouts))
        if len(i.board_cutouts) == 1:
            miss = area(i.board_cutouts[0]) - (60 - cut_off(2))
            check(f'{label}: its area', -chord_error(2) <= miss <= 1e-6, f'{miss:.6f} mm2')
    # tilted by 45 degrees a square of 20 reaches 14.142 from its middle, less
    # what the rounded corner lacks: r (sqrt 2 - 1)
    b = read(board(tmp, 'b', part(rect(-10, -10, 10, 10, 4, 'fp'), 45))).board_bounds
    reach = 10 * math.sqrt(2) - 4 * (math.sqrt(2) - 1)
    check('the bounds of a tilted outline', all(abs(v - w) <= kp.BOUNDS_CHORD_EPS for v, w in zip(
        b, (20 - reach, 15 - reach, 20 + reach, 15 + reach))), b)


def test_sharp_ones(tmp):
    print('C. sharp corners')
    for label, r in (('no radius', None), ('radius 0', 0), ('a rounding under the chord error', 0.001)):
        i = read(board(tmp, 'c', rect(0, 0, W, H, r)))
        check(f'{label}: no ring, the bounds', not i.board_outlines and i.board_bounds == (0, 0, W, H),
              (len(i.board_outlines), i.board_bounds))
    i = read(board(tmp, 'c', rect(0, 0, W, H) + part(rect(-5, -3, 5, 3, None, 'fp'), 45)))
    check('a sharp window has its four corners', [len(c) for c in i.board_cutouts] == [4], i.board_cutouts)


def test_check_drc(tmp):
    print('D. check_drc')
    track = '(segment (start {0} {1}) (end {2} {3}) (width 0.25) (layer "F.Cu") (net 1))\n'
    for label, ends, found in (('a track in the cut-off corner', (0.8, 0.8, 20, 0.8), True),
                               ('a track inside', (4, 4, 20, 4), False)):
        path = board(tmp, 'd', rect(0, 0, W, H, R) + track.format(*ends))
        r = tool('py_router/check_drc.py', path, '--clearance', '0.2', '--board-edge-clearance', str(EDGE))
        named = re.search(r'(?i)board.edge violations?.*\(\d+\)|track-board-edge|segment-board-edge', r.stdout)
        check(f'{label}: {"named" if found else "passed"}',
              (r.returncode != 0 and bool(named)) == found and ('NO DRC VIOLATIONS' in r.stdout) != found,
              '' if found else r.stdout.strip().split('\n')[-1][:80])


def test_route(tmp):
    print('E. route.py')
    # round the large pad the way through the cut-off corner is the short one
    path = board(tmp, 'e', rect(0, 0, W, H, R) + pad('P1', 0.8, 10.6, 0.6, 1) + pad('P2', 10.6, 0.8, 0.6, 1)
                 + pad('P3', 6.5, 6.5, 6.4, 2, through=True))
    out = os.path.join(tmp, 'e_out.kicad_pcb')
    r = tool('py_router/route.py', path, out, '--nets', 'A', '--track-width', '0.2', '--clearance', '0.2',
             '--board-edge-clearance', str(EDGE), '--via-size', '0.5', '--via-drill', '0.3')
    text = open(evidence(out), encoding='utf-8').read()
    tracks = [tuple(map(float, m)) for m in re.findall(
        r'\(segment\s+\(start (\S+) (\S+)\)\s+\(end (\S+) (\S+)\)', text)]
    worst = max((off_the_board(x1 + (x2 - x1) * k / 50, y1 + (y2 - y1) * k / 50, EDGE + 0.1)
                 for x1, y1, x2, y2 in tracks for k in range(51)), default=9.0)
    check('the net is joined', r.returncode == 0 and bool(tracks), tracks)
    check('every track keeps its distance from the round edge', worst < 0.002, f'{worst:.3f} mm short')


def test_placement(tmp):
    print('F. a part in the corner')
    path = board(tmp, 'f', rect(0, 0, W, H, R) + pad('P1', 20, 15, 1, 1) + pad('P2', 30, 15, 1, 1))
    for label, x, y, code in (('in the cut-off corner: refused', 1.5, 1.5, 4), ('inside: set', 5, 5, 0)):
        r = tool('py_placer/place_pose.py', path, os.path.join(tmp, 'f_out.kicad_pcb'), 'set', 'P2', str(x), str(y))
        m = re.search(r'JSON_SUMMARY: (\{.*\})', r.stdout)
        after = json.loads(m.group(1)) if m else {}
        check(label, r.returncode == code and (code == 0 or 'oob_pad_count 0 -> 1' in r.stdout + r.stderr),
              (r.returncode, after.get('exit_code')))


def main():
    tmp = tempfile.mkdtemp(prefix='rounded_outline_')
    try:
        for t in (test_the_outline, test_windows, test_sharp_ones, test_check_drc, test_route, test_placement):
            t(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('FAILED: ' + ', '.join(FAILURES) if FAILURES else 'PASS')
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
