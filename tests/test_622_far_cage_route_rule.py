#!/usr/bin/env python3
"""The far cage test asks what the route step can lay, and it is asked of every ball whose net has a pad on another
part (awx/route_bus.py: _caged_on, _far_caged, walls_made; rust_router/src/cage.rs: far_cage_test, ViaSites).

  python3 tests/test_622_far_cage_route_rule.py

1. A VIA SITE IS THE ROUTE STEP'S. The far test's via site is measured at the tap grid's point on the walls' own
   shapes, held to the route step's keep-outs at its finest grid (routing_defaults.RESCUE_GRID_STEP): half a cell
   more off a pad's corner -- for a round ball everywhere but along its axes. On a synthetic two-layer board -- a 3x3
   array of 0.4 mm round balls at a 0.6 mm pitch, its middle ball on SIG fenced in on the front, the back under the
   array standing copper but for a channel out from the site between it and its lower right neighbour, SIG's other
   pad 15 mm off -- the middle ball's only way is a via on that site, its room off the four balls 0.164 mm:
   a. a via with 0.018 mm to spare: FREE;
   b. a via with 0.005 mm to spare -- inside the half cell the far test keeps off a pad's corner: CAGED;
   c. a via 0.005 mm too wide: CAGED;
   (a-c the raster's verdicts, before _far_caged asks a free ball again on the route step's own grid) and
   d. ON THE ROUTE STEP'S OWN GRIDS, the same array half a cell off its main one (0.1 mm: the board has no fine-pitch
      part): no point of that holds the via with 0.018 mm to spare, a point of its rescue's (0.025 mm) does: FREE.
2. THE FAR QUESTION IS ASKED WHEREVER THE NET'S OTHER PAD IS. A ball free in its view by the view's edge, whose net's
   only other pad (2 mm off, inside the view) a fixed net's copper rings on both layers: _caged_on reads it CAGED
   (it was asked only past the view, and read free); without the ring, FREE. And the remedy sees the wall the grade
   sees: walls_made names the ring's net as what walls it in.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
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


def ring(cx, cy, d, net, tag, layer='F.Cu'):
    c = [(cx - d, cy - d), (cx + d, cy - d), (cx + d, cy + d), (cx - d, cy + d)]
    return [seg(*c[i], *c[(i + 1) % 4], net, layer=layer, uid=f'{tag}-{i}') for i in range(4)]


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return p, parse_kicad_pcb(p)


# 1. the route step's via site
PITCH, BALL = 0.6, 0.4
CX, CY = 20.6, 16.3     # (the site on the tap grid, where the raster read a via 0.005 mm short free)
TRACK, CLEAR = 0.075, 0.06
ROOM = (2 * PITCH ** 2) ** 0.5 / 2 - BALL / 2 - CLEAR        # (the site's room off the four balls round it)


def array_board(cx, cy):
    pads = []
    for i in range(3):
        for j in range(3):
            k = 3 * i + j + 1
            net = 1 if k == 5 else k + 2
            pads.append(f'    (pad "{k}" smd circle (at {(j - 1) * PITCH} {(i - 1) * PITCH}) (size {BALL} {BALL}) '
                        f'(layers "F.Cu" "F.Mask") (net {net} "{"SIG" if net == 1 else f"N{net}"}") (uuid "u1-p{k}"))')
    nets = ['', 'SIG', 'FENCE'] + [f'N{k + 2}' for k in range(1, 10)]
    items = [footprint('U1', cx, cy, pads),
             footprint('R1', cx + 15, cy, ['    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") '
                                           '(net 1 "SIG") (uuid "r1-p1"))'])]
    items += ring(cx, cy, PITCH + BALL / 2 + 0.15, 2, 'fence')
    for k in range(21):
        dy = -1.0 + 0.1 * k
        x1 = -0.05 if 0.05 < dy < 0.55 else 1.0
        items.append(seg(cx - 1.0, cy + dy, cx + x1, cy + dy, 2, layer='B.Cu', uid=f'back-{k}'))
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


tmp = tempfile.mkdtemp()
try:
    def crop_of(cx, cy):
        _p, pcb = load(array_board(cx, cy), tmp, 'array.kicad_pcb')
        ball = next(p for p in pcb.footprints['U1'].pads if p.pad_number == '5')
        fixed = {i for i, nn in pcb.nets.items() if nn.name == 'FENCE'}
        return (pcb, ball, rb._CageCrop(pcb, lambda o: o.net_id in fixed or is_immutable_copper(o)),
                [p for p in pcb.nets[ball.net_id].pads if p.component_ref != 'U1'])
    pcb, ball, a, to = crop_of(CX, CY)
    for spare, want, why in ((0.018, False, 'a. a via with 0.018 mm to spare: FREE'),
                             (0.005, True, 'b. a via with 0.005 mm to spare, inside the half cell the far test keeps: CAGED'),
                             (-0.005, True, 'c. a via 0.005 mm too wide: CAGED')):
        via = 2 * (ROOM - spare)
        grid = rb._on_route_grid
        rb._on_route_grid = lambda a_, b_, r_, t_, v_, caged, args: caged      # (the raster's verdict alone)
        try:
            got = bool(rb._far_caged(a, [ball], (TRACK, via, CLEAR), to)[0])
        finally:
            rb._on_route_grid = grid
        check(f'1{why} (via {via:.4f})', got == want, got)
    rung = (TRACK, 2 * (ROOM - 0.018), CLEAR)
    pcb, ball, a, to = crop_of(CX + 0.05, CY + 0.05)
    main_ = rb._shut_on_grid(a, [ball], rung, to, [0], rb._route_grid(pcb), (CX - 5, CY - 5, CX + 20, CY + 5))
    check('1d. the via with 0.018 mm to spare: shut on the route step\'s main grid', main_ == [0], main_)
    got = bool(rb._far_caged(a, [ball], rung, to)[0])
    check('1d. ... and FREE: its rescue\'s grid holds the via', got is False, got)

    # 2. the far question wherever the net's other pad is
    def near_board(fence):
        pads = [f'    (pad "{3 * i + j + 1}" smd rect (at {j - 1} {i - 1}) (size 0.5 0.5) (layers "F.Cu" "F.Mask")'
                + (' (net 1 "SIG")' if 3 * i + j + 1 == 5 else '') + f' (uuid "u1-p{3 * i + j + 1}"))'
                for i in range(3) for j in range(3)]
        items = [footprint('U1', CX, CY, pads),
                 footprint('R1', CX + 2.0, CY, ['    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" '
                                                      '"F.Mask") (net 1 "SIG") (uuid "r1-p1"))'])]
        if fence:
            items += ring(CX + 2.0, CY, 0.45, 2, 'ringf')
            items += [seg(CX + 1.5, CY - 0.5 + 0.1 * k, CX + 2.5, CY - 0.5 + 0.1 * k, 2, layer='B.Cu', uid=f'under-{k}')
                      for k in range(11)]
        body = [f'  (net {i} "{nm}")' for i, nm in enumerate(['', 'SIG', 'FENCE'])] + items + [EDGE]
        return HEAD + '\n' + '\n'.join(body) + '\n)\n'
    rung = (TRACK, 0.2, CLEAR)
    bare_p, bare = load(near_board(False), tmp, 'bare.kicad_pcb')
    ringed_p, ringed = load(near_board(True), tmp, 'ringed.kicad_pcb')
    fx = {i for i, nn in ringed.nets.items() if nn.name == 'FENCE'}
    ball = next(p for p in ringed.footprints['U1'].pads if p.pad_number == '5')
    crop = rb._cropped(ringed, ringed.footprints['U1'])
    check('2. (the fixture) the ball is free in its own view: the near test',
          not rb._caged(rb._walls(crop, fx, ball.net_id, is_immutable_copper), ball, *rung))
    got = rb._caged_on(ringed, {'U1': ['5']}, fx, rung)
    check('2. its net\'s other pad 2 mm off, ringed on both layers: CAGED', got == ['U1.5'], got)
    got = rb._caged_on(bare, {'U1': ['5']}, fx, rung)
    check('2. ...the ring gone: FREE', got == [], got)
    with contextlib.redirect_stdout(io.StringIO()):
        got = rb.walls_made(bare_p, ringed_p, ['U1'], ['FENCE'], ['FENCE'])
    check('2. the remedy sees the wall the grade sees: walls_made names the ring\'s net',
          got == {'U1.5': ['FENCE']}, got)
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'{N[0] - len(BAD)}/{N[0]} passed' + (f' -- FAILED: {len(BAD)}' if BAD else ''))
sys.exit(1 if BAD else 0)
