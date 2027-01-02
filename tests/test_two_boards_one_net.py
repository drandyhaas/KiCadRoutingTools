#!/usr/bin/env python3
"""A file with TWO boards on it: a ground net whole on each is not open, however many pours it has.

  python3 tests/test_two_boards_one_net.py

Edge.Cuts clips a pour per board, so KiCad always reports the net's two halves unconnected, and no copper can join
them: check_connected exempts such a link. KiCad reports a link that ends in a pour at the pour's FIRST CORNER,
wherever the island is. With one pour both ends stood on one corner, and the island within a millimetre of it was asked;
with a pour on each face the two corners differ, both off the boards, and were read as two places on no board: a net
whole on each board graded open.

1. a pour on each face over both boards, the net whole on each: not open;
2. ...with one pour, its corner far from any island: not open;
3. ...the net in two pieces on ONE of the boards: open;
4. ...KiCad's own fill not to be had: open (the flag stays where nothing can be asked);
5. a link between two tracks on the two boards needs no fill: not open;
6. a net on its pour alone that the modelled fill finds open on one of the boards and KiCad does not: not open;
7. ...the same board, no KiCad to ask: open, on the modelled fill's word;
8. on a file of one board, whole on the modelled fill but for a pad off the board, and in two pieces in KiCad's: open.

No KiCad needed: its answers (kicad_unconnected, refill_islands) are given.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import check_connected  # noqa: E402
import kicad_exact_fill  # noqa: E402
import board_check  # noqa: E402
import kicad_oracle  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


LEFT, RIGHT = rect(0, 0, 20, 20), rect(30, 0, 50, 20)        # (the two boards)
AREA = rect(-2, -2, 52, 22)                                   # (a pour over both)


def edge(poly, k):
    return ''.join(f'\t(gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type default))'
                   f' (layer "Edge.Cuts") (uuid "0000000{k}-0000-0000-0000-00000000000{i}"))\n'
                   for i, (a, b) in enumerate(zip(poly, poly[1:] + poly[:1])))


def part(ref, x, y, k):
    return (f'\t(footprint "T:H" (layer "F.Cu") (uuid "1000000{k}-0000-0000-0000-000000000000") (at {x} {y})\n'
            f'\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS"))\n'
            f'\t\t(pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu" "*.Mask") (net 1 "GND")'
            f' (uuid "2000000{k}-0000-0000-0000-000000000000")))\n')


def zone(layer, k, first=0, area=AREA):
    pts = area[first:] + area[:first]
    return (f'\t(zone (net 1) (net_name "GND") (layer "{layer}") (uuid "3000000{k}-0000-0000-0000-000000000000")'
            f' (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.2) (fill yes)\n\t\t(polygon (pts '
            + ' '.join(f'(xy {x} {y})' for x, y in pts) + ')))\n')


def track(x0, x1, y, k):
    return (f'\t(segment (start {x0} {y}) (end {x1} {y}) (width 0.2) (layer "F.Cu") (net 1)'
            f' (uuid "4000000{k}-0000-0000-0000-000000000000"))\n')


PARTS = [('J1', 5, 5), ('J2', 15, 15), ('J3', 35, 5), ('J4', 45, 15)]
work = tempfile.mkdtemp()


def open_nets(name, zones, links, islands, tracks='', parts=PARTS, boards=(LEFT, RIGHT)):
    """the nets check_connected finds open on the two-board file, KiCad's answers `links` and `islands` given"""
    path = os.path.join(work, name + '.kicad_pcb')
    open(path, 'w').write(
        '(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")\n'
        '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n\t(net 0 "")\n\t(net 1 "GND")\n'
        + ''.join(edge(b, k) for k, b in enumerate(boards, 1)) + ''.join(part(r, x, y, i) for i, (r, x, y) in enumerate(parts))
        + zones + tracks + ')\n')
    kicad_oracle.find_kicad_cli = lambda *a, **k: 'kicad-cli'
    board_check.links = lambda *a, **k: links
    kicad_exact_fill.refill_islands = lambda *a, **k: islands
    with contextlib.redirect_stdout(io.StringIO()):
        got = check_connected.run_connectivity_check(path)
    return sorted({i['net_name'] for i in got})


def inside(poly, d=0.5):
    (x0, y0), (x1, y1) = poly[0], poly[2]
    return rect(x0 + d, y0 + d, x1 - d, y1 - d)


BOTH = zone('B.Cu', 1) + zone('F.Cu', 2, first=3)
FACES = ('GND', (-2.0, 22.0, 'F.Cu', 'zone'), (-2.0, -2.0, 'B.Cu', 'zone'))
whole = {('GND', 'F.Cu'): [inside(LEFT), inside(RIGHT)], ('GND', 'B.Cu'): [inside(LEFT), inside(RIGHT)]}
got = open_nets('both', BOTH, [FACES], whole)
check('1. a pour on each face, the net whole on each board: not open', got == [], got)
got = open_nets('one', zone('B.Cu', 1), [('GND', (-2.0, -2.0, 'B.Cu', 'zone'), (-2.0, -2.0, 'B.Cu', 'zone'))],
                {('GND', 'B.Cu'): [inside(LEFT), inside(RIGHT)]})
check('2. one pour: not open', got == [], got)
cut = {('GND', 'F.Cu'): [rect(1, 1, 9, 19), rect(11, 1, 19, 19), inside(RIGHT)], ('GND', 'B.Cu'): [inside(RIGHT)]}
got = open_nets('cut', BOTH, [FACES, FACES], cut)
check('3. in two pieces on one of the boards: open', got == ['GND'], got)
got = open_nets('nofill', BOTH, [FACES], None)
check('4. KiCad\'s fill not to be had: the flag stays', got == ['GND'], got)
got = open_nets('tracks', BOTH, [('GND', (5.0, 5.0, 'F.Cu', 'track'), (35.0, 5.0, 'F.Cu', 'track'))], None,
                tracks=track(5, 8, 5, 1) + track(35, 38, 5, 2))
check('5. a link between tracks of the two boards: not open, no fill asked', got == [], got)
SHORT = zone('F.Cu', 1, area=[(-2, -2), (52, -2), (52, 22), (30, 22), (30, 10), (-2, 10)])     # (not under J2)
got = open_nets('short', SHORT, [FACES], whole)
check('6. open on the modelled fill, whole on each board in KiCad\'s: not open', got == [], got)
got = open_nets('alone', SHORT, None, None)
check('7. no KiCad to ask: open on the modelled fill', got == ['GND'], got)
got = open_nets('off', BOTH, [('GND', (5.0, 5.0, 'F.Cu', 'pad'), (15.0, 15.0, 'F.Cu', 'pad'))], cut,
                parts=PARTS[:2] + [('J5', 25, 10)], boards=(LEFT,))
check('8. whole on the modelled fill but for a pad off the board, in pieces in KiCad\'s: open', got == ['GND'], got)

shutil.rmtree(work, ignore_errors=True)
print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
sys.exit(1 if BAD else 0)
