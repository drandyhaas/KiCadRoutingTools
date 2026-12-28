#!/usr/bin/env python3
"""The ball-array fan-out runs in the eight directions, every method of it.

Its engines lay 45-degree geometry, but the ends did not keep to it: the
under-pad engine's first piece went from the ball's own centre to a corner of
its search lattice, its last one from the lattice to the routing grid; a gap via
of an array with two pitches stood at no 45 degrees from its ball; the two legs
of a stacked pair slanted to their lanes over a millimetre or two; and the
channel engine rounded its end jog to the grid, and laid it at an angle of its
own on the middle layers. Now a hair is one short step at 45 degrees and
everything else runs on straight.

1. The channel engine's end jog over random exits, layers and grids: every piece
   in one of the eight directions, never back, the end on the grid; and the two
   legs of a pair off the grid at their spacing through the turn.
2. The stairs the under-pad search climbs round a ball become a straight piece and
   a diagonal: of random ones, the way is as long, keeps its ends and is clear, and
   nowhere do two pieces that run alike have one between them that could stand
   before or after them.
3. What the search's lattice says of a straight run from node to node is what the
   nodes on it say, in all eight directions: read half a cell on, a diagonal that
   falls on one axis and rises on the other was read one cell beside itself, and a
   run was laid 0.0085 mm into a ball's clearance.
4. Whole arrays laid by each method, of one pitch and of two, their balls off the
   search lattice, with and without pairs side by side, one behind the other and
   deep inside, laid ahead of the method and by it: no ball fails, no piece longer
   than a grid step stands at any other angle, the copper of two nets keeps its
   clearance, and every single escape ends on the grid (not one of the outer ring
   that a pair shuts in between its two tracks: no turn of 45 degrees is clear there).

    python3 tests/test_bga_fanout_at_45.py
"""
import contextlib
import io
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

import eight_ways                                                         # noqa: E402
from bga_fanout import generate_bga_fanout                                # noqa: E402
from bga_fanout.geometry import calculate_jog_end                         # noqa: E402
from bga_fanout.underpad import _fewer_turns, _Occ                        # noqa: E402
from geometry_utils import (off_eight_directions,                         # noqa: E402
                            point_to_segment_distance as point_gap,
                            segment_to_segment_distance as piece_gap)
from kicad_parser import BoardInfo, Footprint                             # noqa: E402
from synth import make_net, make_pad, make_pcb, pairs_left_to_the_method  # noqa: E402

FAILS = []
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
OUT = {'right': (1, 0), 'left': (-1, 0), 'down': (0, 1), 'up': (0, -1)}


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def off_45(a, b):
    return off_eight_directions(b[0] - a[0], b[1] - a[1])


def on_grid(p, g):
    return all(abs(v / g - round(v / g)) < 1e-6 for v in p)


def pieces(pts):
    return list(zip(pts, pts[1:]))


# ---- 1: the end jogs
def jogs():
    print('1. the channel engine\'s end jogs')
    rng = random.Random(3)
    slanted = back = off_grid = near = 0
    for _ in range(5000):
        layers = LAYERS[:rng.randint(1, 4)]
        layer, way, grid = rng.choice(layers), rng.choice(list(OUT)), rng.choice((0.0, 0.05, 0.1))
        out, right = OUT[way], (-OUT[way][1], OUT[way][0])
        spacing, length = rng.choice((0.2, 0.19, 0.3)), rng.choice((0.2, 0.25, 0.4, 0.5))
        at = rng.uniform(0, 50), rng.uniform(0, 50)
        beside = at[0] + right[0] * spacing, at[1] + right[1] * spacing
        to_right = len(layers) > 1 and 2 * layers.index(layer) >= len(layers) - 1

        def leg(q, pair=False, outside=False):
            end, turn = calculate_jog_end(q, way, layer, layers, length, pair, outside, spacing, grid)
            return [q] + [turn] * (turn is not None) + [end]
        single = leg(at)
        legs = [leg(at, True, to_right), leg(beside, True, not to_right)]
        for pts in [single] + legs:
            slanted += any(off_45(a, b) > 1e-6 for a, b in pieces(pts))
            back += any((b[0] - a[0]) * out[0] + (b[1] - a[1]) * out[1] < -1e-9 for a, b in pieces(pts))
            off_grid += grid > 0 and not on_grid(pts[-1], grid)
        near += grid == 0 and min(piece_gap(*a, *b, *c, *d) for a, b in pieces(legs[0])
                                  for c, d in pieces(legs[1])) < spacing - 1e-6
    check('every piece runs in one of the eight directions', not slanted, slanted)
    check('no piece runs back', not back, back)
    check('every end stands on the grid', not off_grid, off_grid)
    check('a pair keeps its spacing through the turn', not near, near)


# ---- 2: stairs
def stairs():
    print('2. stairs round a ball')
    rng = random.Random(5)
    longer = moved = shut = left = before = after = 0
    for _ in range(300):
        # E, NE, N and back to E by a random mix of steps, clear of a ball it goes round
        steps = [rng.choice(two) for two in (((1, 0), (1, 1)), ((1, 1), (0, 1)), ((0, 1), (1, 1)), ((1, 1), (1, 0)))
                 for _ in range(rng.randint(2, 9))]
        pts = [(0.0, 0.0)]
        for dx, dy in steps:
            pts.append((pts[-1][0] + 0.025 * dx, pts[-1][1] + 0.025 * dy))
        ball = pts[len(pts) // 2][0] - 0.3, pts[len(pts) // 2][1] + 0.3
        radius = min(point_gap(*ball, *a, *b) for a, b in pieces(pts)) - 1e-6

        def clear(a, b):
            return point_gap(*ball, *a, *b) >= radius
        new = _fewer_turns(list(pts), clear)
        length = [sum(math.dist(a, b) for a, b in pieces(p)) for p in (pts, new)]
        longer += abs(length[0] - length[1]) > 1e-9
        moved += new[0] != pts[0] or math.dist(new[-1], pts[-1]) > 1e-9
        shut += not all(clear(a, b) for a, b in pieces(new))
        for a, b, c, d in zip(new, new[1:], new[2:], new[3:]):
            u, v = (b[0] - a[0], b[1] - a[1]), (d[0] - c[0], d[1] - c[1])
            if abs(u[0] * v[1] - u[1] * v[0]) < 1e-9 and u[0] * v[0] + u[1] * v[1] > 0:
                left += any(clear(a, q) and clear(q, d) for q in ((b[0] + v[0], b[1] + v[1]),
                                                                 (c[0] - u[0], c[1] - u[1])))
        before, after = before + len(eight_ways.corners(pts)) - 1, after + len(new) - 1
    check('as long as they were', not longer, longer)
    check('from the same point to the same point', not moved, moved)
    check('clear of the ball', not shut, shut)
    check('no two pieces left that could be one', not left, left)
    check('less than half as many pieces', after < before / 2, (before, after))


# ---- 4: whole arrays
def runs():
    print('3. a straight run on the search lattice')
    rng, res, wrong, near = random.Random(3), 1.0 / 32, [], []
    occ = _Occ((0.0, 0.0, 8.0, 8.0), res, ['F.Cu'])
    balls = [(x + 1e-7, y - 1e-7) for x in range(1, 8) for y in range(1, 8)]
    for x, y in balls:
        occ.block_layer(0, x, y, 0.34)
    for _ in range(4000):
        a, k = (rng.randrange(256), rng.randrange(256)), rng.randrange(1, 60)
        d = rng.choice([(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)])
        b = (a[0] + k * d[0], a[1] + k * d[1])
        if not (0 <= b[0] < 256 and 0 <= b[1] < 256):
            continue
        said = occ.seg_clear(0, occ.xy(*a), occ.xy(*b))
        if said != all(not occ.blocked(0, a[0] + i * d[0], a[1] + i * d[1]) for i in range(k + 1)):
            wrong.append((a, d, k))
        if said:
            near.append(min(point_gap(*c, *occ.xy(*a), *occ.xy(*b)) for c in balls))
    check('it is clear where the nodes on it are, blocked where one is', not wrong, f'{len(wrong)}, e.g. {wrong[:3]}')
    check('a clear one stands off the balls but for the half cell between two nodes',
          min(near) > 0.34 - 0.001, f'{min(near):.4f} of 0.34')


def array(n, pitch, at, pairs):
    """An n x n array of balls, each of a net of its own with a pad far off, and the pairs
    ((column, row) of P, the same of N) in it."""
    name = {}
    for k, (p, q) in enumerate(pairs):
        name[p], name[q] = f'D{k}_P', f'D{k}_N'
    balls, far, nets = [], [], {}
    for j in range(n):
        for i in range(n):
            net = 1 + j * n + i
            x, y = i * pitch[0], j * pitch[1]
            label = name.get((i, j), f'S{net}')
            balls.append(make_pad(net, at[0] + x, at[1] + y, num=f'{chr(65 + j)}{i + 1}', net_name=label,
                                  size_x=0.35, size_y=0.35, shape='circle', local_x=x, local_y=y))
            far.append(make_pad(net, at[0] + 40 + i, at[1] + j, ref='J1', num=str(net), net_name=label,
                                local_x=40 + i, local_y=j))
            nets[net] = make_net(net, label)
            nets[net].pads = [balls[-1], far[-1]]
    fps = {ref: Footprint(reference=ref, footprint_name='test:' + ref, x=at[0], y=at[1], rotation=0.0,
                          layer='F.Cu', pads=pads) for ref, pads in (('U1', balls), ('J1', far))}
    info = BoardInfo(layers={k: l for k, l in enumerate(LAYERS)}, copper_layers=list(LAYERS),
                     board_bounds=(at[0] - 10, at[1] - 10, at[0] + 60, at[1] + 30))
    return make_pcb(nets=nets, footprints=fps, board_info=info,
                    pads_by_net={k: v.pads for k, v in nets.items()})


#: side by side at an edge, one behind the other at an edge, and the two kinds inside
PAIRS = [((2, 0), (3, 0)), ((5, 0), (5, 1)), ((0, 4), (1, 4)), ((3, 3), (4, 3)), ((6, 4), (6, 5))]


def arrays():
    print('4. whole arrays')
    track, clearance, gap, grid = 0.1, 0.1, 0.12, 0.1
    for method in ('channel', 'underpad', 'dogbone'):
        for pitch in ((0.8, 0.8), (0.65, 0.8), (0.8, 1.0)):
            for pairs, ahead in (([], False), (PAIRS, False), (PAIRS, True)):
                tag = f"{method}, {pitch[0]:g} x {pitch[1]:g} mm{', pairs' if pairs else ''}{' laid ahead' * ahead}"
                pcb = array(8, pitch, (10.0137, 10.0291), pairs)
                with contextlib.redirect_stdout(io.StringIO()), contextlib.nullcontext() if ahead else pairs_left_to_the_method():
                    tracks, vias, _gone, failed = generate_bga_fanout(
                        pcb.footprints['U1'], pcb, layers=LAYERS, track_width=track, clearance=clearance,
                        diff_pair_gap=gap, via_size=0.35, via_drill=0.2, grid_step=grid,
                        diff_pair_patterns=['*'] if pairs else None, escape_method=method)
                check(f'{tag}: every ball escapes', not failed and len({t['net_id'] for t in tracks}) == 64,
                      (failed, len({t['net_id'] for t in tracks})))
                slanted = [t for t in tracks if off_45(t['start'], t['end']) > 1e-4
                           and math.dist(t['start'], t['end']) > grid + 1e-6]
                check(f'{tag}: every piece longer than a grid step in one of the eight directions', not slanted,
                      [(pcb.nets[t['net_id']].name, t['layer'], t['start'], t['end']) for t in slanted[:3]])
                base = {k: v.name[:-2] if v.name[0] == 'D' else v.name for k, v in pcb.nets.items()}
                close = [(pcb.nets[t['net_id']].name, pcb.nets[u['net_id']].name)
                         for i, t in enumerate(tracks) for u in tracks[i + 1:]
                         if t['layer'] == u['layer'] and t['net_id'] != u['net_id']
                         and piece_gap(*t['start'], *t['end'], *u['start'], *u['end'])
                         < track + (gap if base[t['net_id']] == base[u['net_id']] else clearance) - 1e-4]
                check(f'{tag}: no two nets\' tracks closer than the clearance', not close, close[:4])
                loose = []
                for net in pcb.nets.values():
                    ends = [(t['layer'], tuple(round(v, 5) for v in p)) for t in tracks if t['net_id'] == net.net_id
                            for p in (t['start'], t['end'])]
                    ball = net.pads[0]
                    done = [(ball.global_x, ball.global_y)] + [(v['x'], v['y']) for v in vias
                                                               if v['net_id'] == net.net_id]
                    ring = pcb.footprints['U1'].pads.index(ball) % 8 in (0, 7)
                    if net.name[0] == 'S' and not (ahead and ring) and any(
                            ends.count(e) == 1 and not on_grid(e[1], grid) and all(math.dist(e[1], q) > 0.05 for q in done)
                            for e in ends):
                        loose.append(net.name)
                check(f'{tag}: every single escape ends on the grid', not loose, loose[:6])


def main():
    jogs()
    stairs()
    runs()
    arrays()
    print(f'FAIL: {len(FAILS)} check(s)' if FAILS else 'PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
