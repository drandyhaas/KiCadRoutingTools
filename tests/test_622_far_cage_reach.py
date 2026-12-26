"""The bus step's walled grade: a way out round the bus's copper is a way out.

`route_bus.walled_grade` asks a ball that is free in its near view, and whose
net's nearest pad off its part lies past that view, again over the whole way
to its net (`_far_caged`): in a box round the ball, its net's far pads and its
part. That box's edge is NO way out. So a ball whose only way runs round the
far end of the bus's own lanes read walled when that end stood past the box's
edge, and free when the same lanes ended inside it -- ways of the same kind and
length. A ball the grade reads walled fails the bus step, though a track of the finest
size a later step draws reaches its net. A ball caged in its own box is
therefore asked once more in the box that also holds the bus's copper.

On synthetic boards, no routing: a 3x3 array whose middle ball is on SIG, R1's
pad on SIG 10 mm east, and a straight wall of the bus net's track between them
on both copper layers.

1. the wall ending past the own box's south edge: the way round its end leaves
   that box -- the ball is NOT walled;
2. the wall ending inside the own box: the way round its end stays inside --
   not walled (the same verdict as 1: only the box differed);
3. the control: the wall closed into a ring round R1 -- the ball is walled,
   in any box.
"""
import contextlib
import io
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import evidence  # noqa: E402

PITCH = 1.0             # the array's pitch, mm
CX, CY = 20.0, 15.0     # the array's middle ball
RX = 30.0               # R1's pad, on the ball's row
WX = 25.0               # the wall, half way between
WALL_TOP = 2.0
# The own box's south edge: the array's lowest pads and R1's, a view (route_bus.CAGE_VIEW) below them
BOX_SOUTH = CY + PITCH + 4.0


def board(wall_end=None, ring=False):
    """a two-layer 40 x 30 mm board: U1, a 3x3 array of 0.5 mm pads (the middle one on SIG, the rest on no net),
    R1's pad on SIG at RX, and on both layers BUS1's track along x = WX from WALL_TOP to `wall_end` -- with `ring`,
    closed on R1's side into a rectangle round R1"""
    nets = ['', 'SIG', 'BUS1']
    pads = []
    for i in range(3):
        for j in range(3):
            k = 3 * i + j + 1
            netf = ' (net 1 "SIG")' if k == 5 else ''
            pads.append(f'    (pad "{k}" smd rect (at {(j - 1) * PITCH} {(i - 1) * PITCH}) (size 0.5 0.5) '
                        f'(layers "F.Cu" "F.Mask"){netf} (uuid "u1-p{k}"))')
    items = [
        f'  (footprint "synth:ARRAY3" (layer "F.Cu") (uuid "u1") (at {CX} {CY})\n'
        f'    (property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS") (uuid "u1-ref")\n'
        f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )',
        f'  (footprint "synth:P" (layer "F.Cu") (uuid "r1") (at {RX} {CY})\n'
        f'    (property "Reference" "R1" (at 0 -2 0) (layer "F.SilkS") (uuid "r1-ref")\n'
        f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
        f'    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") (net 1 "SIG") (uuid "r1-p1"))\n  )']
    if wall_end is not None:
        pts = [(WX, WALL_TOP), (WX, wall_end)]
        if ring:
            pts += [(38.0, wall_end), (38.0, WALL_TOP), (WX, WALL_TOP)]
        n = 0
        for layer in ('F.Cu', 'B.Cu'):
            for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                n += 1
                items.append(f'  (segment (start {x1} {y1}) (end {x2} {y2}) (width 0.1) (layer "{layer}") (net 2) '
                             f'(uuid "wall-{n}"))')
    head = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) (39 "F.Mask" user) '
            '(38 "B.Mask" user) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))')
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items
    body.append('  (gr_rect (start 0 0) (end 40 30) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
                '(fill none) (uuid "edge"))')
    return head + '\n' + '\n'.join(body) + '\n)\n'


def grade(before, after):
    """walled_grade of `after` against `before` (texts), U1 the array, BUS1 the bus: (result, its log lines)"""
    import route_bus
    assert BOX_SOUTH == CY + PITCH + route_bus.CAGE_VIEW, 'the test\'s own box is no longer the far test\'s'
    with tempfile.TemporaryDirectory() as tmp:
        paths = []
        for name, text in (('before', before), ('after', after)):
            p = os.path.join(tmp, name + '.kicad_pcb')
            with open(p, 'w', encoding='utf-8') as f:
                f.write(text)
            paths.append(evidence(p, f'the {name} board'))
        lines = []
        with contextlib.redirect_stdout(io.StringIO()):
            got = route_bus.walled_grade(paths[0], paths[1], ['U1'], ['BUS1'], log=lines.append)
    return got, lines


def test_way_round_the_lanes_past_the_box_is_a_way_out():
    got, lines = grade(board(), board(wall_end=BOX_SOUTH + 2.0))
    assert got['balls'] == 1, got
    assert got['walled'] == [], (
        f'U1.5 reaches R1 round the wall\'s south end, {2.0} mm past the far test\'s own box -- a way out, read '
        f'walled: {got["walled"]} {[ln for ln in lines if "WALLED" in ln]}')


def test_way_round_the_lanes_inside_the_box_is_a_way_out():
    got, lines = grade(board(), board(wall_end=BOX_SOUTH - 2.0))
    assert got['balls'] == 1 and got['walled'] == [], (got, lines)


def test_ring_round_the_far_pad_walls_the_ball_in():
    got, lines = grade(board(), board(wall_end=BOX_SOUTH + 2.0, ring=True))
    assert 'U1.5' in got['walled'], (got, lines)
    assert any('WALLED IN by the step' in ln and 'U1.5 (SIG)' in ln for ln in lines), lines


if __name__ == '__main__':
    test_way_round_the_lanes_inside_the_box_is_a_way_out()
    print('inside ok')
    test_ring_round_the_far_pad_walls_the_ball_in()
    print('ring ok')
    test_way_round_the_lanes_past_the_box_is_a_way_out()
    print('ok')
