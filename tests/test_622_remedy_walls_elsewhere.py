#!/usr/bin/env python3
"""A remedy makes no wall elsewhere (awx/route_lanes.py: lift_walls, its walls_elsewhere).

  python3 tests/test_622_remedy_walls_elsewhere.py

Where the lay walls a ball in, its walling lanes are lifted and routed again round the ball's way. The remedy was kept
when its own ball was reached, and that was all it asked: a lane routed again out of its band round a supply pad's via
site closed a ring round two termination resistors' pads and their balls, and two nets shipped open past the lanes.
A remedy is now kept only when the lanes it routed again wall in no ball or pad the board before them left free --
route_bus.walls_made, the grade's own question -- else the next site, else the ball is left walled and said so.

On a synthetic two-layer board -- U1's balls 1 (net NA) and 2 (net NB) in two corridors a fixed lane's copper (W0)
walls on both layers, each ball's net's other pad 15 mm along its corridor on a part of its own -- lane L0 laid across
ball 1's corridor walls it in. The lane routes again only out of its band, and only across ball 2's corridor (a fake
route_lane, so the test needs no router): reached, ball 1 is free and ball 2 walled.
1. (the fixture) the grade's question: ball 1 walled in as laid, ball 2 free; with L0's copper across ball 2's
   corridor, ball 1 free and ball 2 walled.
2. lift_walls asked of ball 1: the remedy is refused at every site, and said so (naming ball 2); the lane stands as
   laid; ball 2 is still free and ball 1 still walled at the end -- a wall left as it was, not moved elsewhere.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import types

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
import route_lanes as rl  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402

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
NETS = ['', 'L0', 'W0', 'NA', 'NB']


def footprint(ref, x, y, pads):
    return (f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def pad(num, x, y, net):
    return (f'    (pad "{num}" smd rect (at {x} {y}) (size 0.5 0.5) (layers "F.Cu" "F.Mask") '
            f'(net {net} "{NETS[net]}") (uuid "p-{num}-{x}-{y}"))')


def seg(x1, y1, x2, y2, net, layer, uid):
    return (f'  (segment (start {x1} {y1}) (end {x2} {y2}) (width 0.2) (layer "{layer}") (net {net}) '
            f'(uuid "{uid}"))')


def corridors():
    """W0's walls on both layers: two corridors, 5 to 30 mm along, y 8-12 (ball 1's) and 12-16 (ball 2's); ball 1's
    closed at x 9, behind the ball, so its way out is ahead of it, where L0 runs: a wall a lane makes, which a remedy
    answers (route_bus.lanes_to_move) -- open behind it to its view's edge, the ball's way out asked no lane to move,
    and no remedy was tried"""
    out = []
    for L in ('F.Cu', 'B.Cu'):
        for y in (8, 12, 16):
            out.append(seg(5, y, 30, y, 2, L, f'w-{L}-{y}'))
        out += [seg(9, 8, 9, 12, 2, L, f'w-{L}-x9'), seg(5, 12, 5, 16, 2, L, f'w-{L}-x5'),
                seg(30, 8, 30, 16, 2, L, f'w-{L}-x30')]
    return out


def across(y0, y1, tag):
    """L0's copper across a corridor at x 11, both layers"""
    return [seg(11, y0, 11, y1, 1, L, f'{tag}-{L}') for L in ('F.Cu', 'B.Cu')]


def board(lane):
    items = [footprint('U1', 10, 12, [pad('1', 0, -2, 3), pad('2', 0, 2, 4)]),
             footprint('R1', 25, 10, [pad('1', 0, 0, 3)]),
             footprint('R2', 25, 14, [pad('1', 0, 0, 4)])] + corridors() + lane
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(NETS)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return p, parse_kicad_pcb(p)


def walled(pcb, key):
    r, n = key.split('.', 1)
    return bool(rb._caged_on(pcb, {r: [n]}, {1, 2}, rb._cage_rung(pcb), reach=rb._cage_reach(pcb, ['L0', 'W0'])))


tmp = tempfile.mkdtemp()
try:
    path, pcb = load(board(across(8, 12, 'up')), tmp, 'laid.kicad_pcb')
    _p, moved = load(board(across(12, 16, 'down')), tmp, 'moved.kicad_pcb')
    check('1. (the fixture) as laid: ball 1 walled in, ball 2 free',
          walled(pcb, 'U1.1') and not walled(pcb, 'U1.2'), (walled(pcb, 'U1.1'), walled(pcb, 'U1.2')))
    check('1. (the fixture) L0 across ball 2\'s corridor: ball 1 free, ball 2 walled in',
          not walled(moved, 'U1.1') and walled(moved, 'U1.2'), (walled(moved, 'U1.1'), walled(moved, 'U1.2')))

    # 2. lift_walls on ball 1, the lane routed again only across ball 2's corridor
    lane = [s for s in pcb.segments if s.net_id == 1]
    calls = []

    class Lanes:
        """route_lane's stand-in: in its band no route; out of it, L0's copper across ball 2's corridor, laid on the
        board as braid's route_lane lays it"""
        members = ['L0']

        def virtual_of(self, later):
            return []

        def virtual_vias_of(self, later):
            return []

        def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
            calls.append((nm, free, slack))
            if not free:
                return None
            segs = [Segment(start_x=11.0, start_y=12.0, end_x=11.0, end_y=16.0, width=0.2, layer=L, net_id=1)
                    for L in ('F.Cu', 'B.Cu')]
            ctx.pcb.segments.extend(segs)
            return segs, []
    ctx = types.SimpleNamespace(pcb=pcb, src_ref={'L0': 'U1'})
    laid = {'L0': (Lanes(), list(lane), [])}
    base_s = [s for s in pcb.segments if s.net_id != 1]
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rl.lift_walls(ctx, laid, {'L0'}, path, ['L0', 'W0'], 'U1', base_s, list(pcb.vias))
    said = out.getvalue()
    check('2. the lane was routed again out of its band (the remedy was tried)',
          any(free for _n, free, _s in calls), calls[:4])
    check('2. each such remedy refused, naming the ball it walled in',
          'walled U1.2 in -- not kept' in said, said[-400:])
    check('2. no remedy kept: the lane stands as laid', [id(s) for s in laid['L0'][1]] == [id(s) for s in lane]
          and sorted(id(s) for s in pcb.segments if s.net_id == 1) == sorted(id(s) for s in lane))
    check('2. ball 2 still free at the end -- the wall was not moved onto it', not walled(ctx.pcb, 'U1.2'))
    check('2. ball 1 left walled in, and said so', walled(ctx.pcb, 'U1.1') and 'U1.1 WALLED IN by L0' in said
          and 'left as laid' in said, said[-400:])
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'{N[0] - len(BAD)}/{N[0]} passed' + (f' -- FAILED: {len(BAD)}' if BAD else ''))
sys.exit(1 if BAD else 0)
