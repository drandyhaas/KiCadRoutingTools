#!/usr/bin/env python3
"""The cage test reads a pad's copper as check_drc grades it, and the walled grade reads balls and pads against one
board (awx/route_bus.py: _CageCrop, _caged_on, walled_grade; rust_router/src/cage.rs).

  python3 tests/test_622_cage_pad_shape.py

1. THE PAD'S TRUE SHAPE. The cage raster stamped every pad as its rectangle, so a round ball was its square: the via
   site between four 0.23 mm balls of a 0.5 mm array had 0.101 mm of room for a via's 0.125 where the copper leaves
   0.149, no ball of the array changed layers, and a ball whose only way out was a via between its neighbours read
   walled in. On a synthetic two-layer board -- a 3x3 array at a 0.6 mm pitch, its middle ball on SIG fenced in on
   the front by standing copper, the back under the array standing copper but for a channel out from the site
   between it and its lower right neighbour, SIG's other pad far off -- the middle ball:
   a. round balls (0.4 mm circles): a via between the balls fits (0.164 of room for 0.125), the ball is FREE;
   b. the same balls as rectangles: 0.081 of room, CAGED;
   c. roundrects with a ratio of 0.5 (round): FREE;
   d. custom octagons in the same 0.4 mm box (their outlines, not their box): FREE;
   e. round balls and a via too wide for the room between them (0.35): CAGED -- the room is measured, not waived.
   Each asked by the near test (_caged) and by _caged_on with the far test, the walled grade's question.
2. ONE REFERENCE. A pad beside an array that the group's field walled in before any lane (another part's pad, the
   bus's copper fenced round it) is free on the board as it came and caged as routed: the grade counts it walled, as
   it counts a ball so walled, and names it walled by the field (`by_field`). The same fence only on the routed board:
   walled, not by the field.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
try:
    import scipy  # noqa: F401
except ImportError:
    print('SKIP: scipy is not installed (the cage test labels its raster with it)')
    sys.exit(77)

import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb, is_immutable_copper  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


HEAD = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
        '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
        '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) (39 "F.Mask" user) '
        '(38 "B.Mask" user) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))')
EDGE = ('  (gr_rect (start 0 0) (end 50 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
        '(fill none) (uuid "edge"))')


def footprint(ref, x, y, pads):
    return (f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def seg(x1, y1, x2, y2, net, layer='F.Cu', w=0.1, uid='s'):
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {w}) (layer "{layer}") '
            f'(net {net}) (uuid "{uid}"))')


def ring(cx, cy, d, net, tag):
    """a square of `net`'s track round (cx, cy), its line `d` off it"""
    c = [(cx - d, cy - d), (cx + d, cy - d), (cx + d, cy + d), (cx - d, cy + d)]
    return [seg(*c[i], *c[(i + 1) % 4], net, uid=f'{tag}-{i}') for i in range(4)]


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return p, parse_kicad_pcb(p)


# 1. the pad's true shape
PITCH, BALL = 0.6, 0.4
CX, CY = 20.0, 16.0
RUNG = (0.075, 0.2, 0.06)       # track, via, clearance


def ball_pad(k, x, y, net, shape):
    netf = f' (net {net} "{"SIG" if net == 1 else f"N{net}"}")'
    if shape == 'custom':
        a = BALL / (2 + 2 ** 0.5)       # a regular octagon in the ball's box
        h = BALL / 2
        pts = [(-h + a, -h), (h - a, -h), (h, -h + a), (h, h - a), (h - a, h), (-h + a, h), (-h, h - a), (-h, -h + a)]
        prim = ' '.join(f'(xy {px:.5f} {py:.5f})' for px, py in pts)
        return (f'    (pad "{k}" smd custom (at {x} {y}) (size 0.1 0.1) (layers "F.Cu" "F.Mask"){netf} '
                f'(options (clearance outline) (anchor circle)) (primitives (gr_poly (pts {prim}) (width 0) '
                f'(fill yes))) (uuid "u1-p{k}"))')
    rr = ' (roundrect_rratio 0.5)' if shape == 'roundrect' else ''
    return (f'    (pad "{k}" smd {shape} (at {x} {y}) (size {BALL} {BALL}) (layers "F.Cu" "F.Mask"){rr}{netf} '
            f'(uuid "u1-p{k}"))')


def array_board(shape):
    """U1: a 3x3 array, its middle ball (5) on SIG, the others each on a net of its own; FENCE's square round the
    array on the front, a ball's room off its outer balls (no via fits between); the back under the array FENCE's but
    for a channel from between the middle ball and its lower right neighbour out past the fence; R1's pad on SIG
    15 mm off"""
    pads = []
    for i in range(3):
        for j in range(3):
            k = 3 * i + j + 1
            pads.append(ball_pad(k, (j - 1) * PITCH, (i - 1) * PITCH, 1 if k == 5 else k + 2, shape))
    nets = ['', 'SIG', 'FENCE'] + [f'N{k + 2}' for k in range(1, 10)]
    items = [footprint('U1', CX, CY, pads),
             footprint('R1', CX + 15, CY, ['    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") '
                                           '(net 1 "SIG") (uuid "r1-p1"))'])]
    items += ring(CX, CY, PITCH + BALL / 2 + 0.15, 2, 'fence')
    # (the back under the array FENCE's too, rows a track apart, but for a channel from beside the middle ball out
    # past the fence: a via of the middle ball's on the back stands in that channel, between the balls or nowhere)
    for k in range(21):
        dy = -1.0 + 0.1 * k
        x0 = -1.0
        x1 = -0.05 if 0.05 < dy < 0.55 else 1.0
        items.append(seg(CX + x0, CY + dy, CX + x1, CY + dy, 2, layer='B.Cu', uid=f'back-{k}'))
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def cases(pcb, via=RUNG[1]):
    """(the near test's verdict, _caged_on's with the far test) for U1.5, FENCE's copper the walls"""
    ball = next(p for p in pcb.footprints['U1'].pads if p.pad_number == '5')
    fixed = {i for i, nn in pcb.nets.items() if nn.name == 'FENCE'}
    rung = (RUNG[0], via, RUNG[2])
    crop = rb._cropped(pcb, pcb.footprints['U1'])
    near = rb._caged(rb._walls(crop, fixed, ball.net_id, is_immutable_copper), ball, *rung)
    far = rb._caged_on(pcb, {'U1': ['5']}, fixed, rung, far=True)
    return bool(near), far == ['U1.5']


tmp = tempfile.mkdtemp()
try:
    for shape, via, want, why in (
            ('circle', RUNG[1], False, 'a. round balls: a via between them fits -- FREE'),
            ('rect', RUNG[1], True, 'b. the same balls as rectangles: no via fits between them -- CAGED'),
            ('roundrect', RUNG[1], False, 'c. roundrects of ratio 0.5 (round): FREE'),
            ('custom', RUNG[1], False, 'd. custom octagons, read by their outlines, not their box: FREE'),
            ('circle', 0.35, True, 'e. round balls, a via too wide for the room between them: CAGED')):
        _p, pcb = load(array_board(shape), tmp, f'{shape}.kicad_pcb')
        if shape == 'custom':
            ball = next(p for p in pcb.footprints['U1'].pads if p.pad_number == '1')
            check('d. (the fixture) the octagon pads carry their outlines', bool(getattr(ball, 'polygons', None)),
                  (ball.shape, ball.size_x, ball.size_y))
        near, far = cases(pcb, via)
        check(f'1{why} (the near test)', near == want, near)
        check(f'1{why} (_caged_on, the far test too)', far == want, far)

    # 2. one reference: a pad the field walled in, free on the board as it came
    def pad_board(fence):
        """U1: a 3x3 array of 0.5 mm pads at 1 mm, its corner ball on the bus's net B0 and the rest on none; C1, a
        capacitor 2 mm off the array, its pad 1 on VX, whose other pad (R1's) stands 12 mm off; `fence`: B0's square
        round C1.1 on the front and B0's copper under it on the back"""
        pads = [f'    (pad "{3 * i + j + 1}" smd rect (at {j - 1} {i - 1}) (size 0.5 0.5) (layers "F.Cu" "F.Mask")'
                + (' (net 1 "B0")' if 3 * i + j + 1 == 9 else '') + f' (uuid "u1-p{3 * i + j + 1}"))'
                for i in range(3) for j in range(3)]
        items = [footprint('U1', CX, CY, pads),
                 footprint('C1', CX + 3.5, CY, ['    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" '
                                                '"F.Mask") (net 2 "VX") (uuid "c1-p1"))',
                                                '    (pad "2" smd rect (at 1 0) (size 0.5 0.5) (layers "F.Cu" '
                                                '"F.Mask") (net 3 "VY") (uuid "c1-p2"))']),
                 footprint('R1', CX + 15.5, CY, ['    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" '
                                                 '"F.Mask") (net 2 "VX") (uuid "r1-p1"))'])]
        items.append(seg(CX + 1, CY + 1, CX + 2.5, CY + 1, 1, uid='b0-lane'))
        if fence:
            items += ring(CX + 3.5, CY, 0.45, 1, 'fence')
            items += [seg(CX + 3.0, CY - 0.5 + 0.1 * k, CX + 4.0, CY - 0.5 + 0.1 * k, 1, layer='B.Cu', uid=f'under-{k}')
                      for k in range(11)]
        nets = ['', 'B0', 'VX', 'VY']
        body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items + [EDGE]
        return HEAD + '\n' + '\n'.join(body) + '\n)\n'
    board, _b = load(pad_board(False), tmp, 'input.kicad_pcb')
    field, _f = load(pad_board(True), tmp, 'field.kicad_pcb')
    routed, _r = load(pad_board(True), tmp, 'routed.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        g = rb.walled_grade(board, routed, ['U1'], ['B0'], log=lambda *a: None, field=field)
    check('2. a pad the field walled in, free on the board as it came: counted walled', g['walled'] == ['C1.1'],
          g['walled'])
    check('2. ...and named walled by the field', g['by_field'] == ['C1.1'], g['by_field'])
    with contextlib.redirect_stdout(io.StringIO()):
        g = rb.walled_grade(board, routed, ['U1'], ['B0'], log=lambda *a: None, field=board)
    check('2. the same fence on the routed board alone: walled, not by the field',
          g['walled'] == ['C1.1'] and g['by_field'] == [], (g['walled'], g['by_field']))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
if BAD:
    print(f'FAILED: {len(BAD)}')
    sys.exit(1)
