#!/usr/bin/env python3
"""The plane-repair site vote scans only the copper that can reach its ring
of via sites, and elects the same blocker.

`_via_site_consensus_blocker` asks `find_via_position_blocker` about every
site of a ring round a pad, and each ask walked every segment and via of the
board. `via_site_copper` hands the asks the rows whose reach (half the via,
half the row, the clearance) meets the box of the ring, in board order.

Checks, on random boards (tracks of every slope and width, vias of several
sizes, several nets, a protected set, sites anywhere in the box, rows placed
just inside and just outside their reach):
  1. every site names the same blocker over the kept rows as over the whole
     board, with and without a protected set;
  2. the cull does drop rows (the check is not the identity);
  3. a track and a via whose copper is just inside a corner site's reach are
     kept and named there; the same rows a little further out are dropped;
  4. the vote over a board elects what a vote over the whole board elects
     (the function before this change, inlined here).

    python3 tests/test_via_site_copper_cull.py
"""
import math
import os
import random
import sys
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo, Net, PCBData, Pad, Segment, Via  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from plane_blocker_detection import (find_via_position_blocker,  # noqa: E402
                                     via_site_copper)
import repair_planes as rdp  # noqa: E402

fails = []
PLANE = 1


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def board(rng, n_seg=600, n_via=150):
    bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'])
    bi.board_bounds = (0.0, 0.0, 40.0, 40.0)
    segs = []
    for _ in range(n_seg):
        x, y = rng.uniform(0, 40), rng.uniform(0, 40)
        if rng.random() < 0.15:
            dx = dy = 0.0                               # zero-length rows
        else:
            a, L = rng.uniform(0, 2 * math.pi), rng.uniform(0.05, 6.0)
            dx, dy = L * math.cos(a), L * math.sin(a)
        segs.append(Segment(start_x=x, start_y=y, end_x=x + dx, end_y=y + dy,
                            width=rng.choice((0.1, 0.15, 0.2, 0.5, 1.0)),
                            layer=rng.choice(('F.Cu', 'B.Cu')),
                            net_id=rng.randint(1, 12)))
    vias = [Via(x=rng.uniform(0, 40), y=rng.uniform(0, 40),
                size=rng.choice((0.3, 0.45, 0.6)), drill=0.2,
                layers=['F.Cu', 'B.Cu'], net_id=rng.randint(1, 12))
            for _ in range(n_via)]
    nets = {i: Net(i, f'/N{i}') for i in range(1, 13)}
    return PCBData(board_info=bi, nets=nets, footprints={}, vias=vias,
                   segments=segs, pads_by_net={})


def cfg(rng):
    return GridRouteConfig(track_width=0.2, clearance=rng.choice((0.09, 0.15, 0.2)),
                           via_size=rng.choice((0.3, 0.45, 0.6)), via_drill=0.2,
                           grid_step=0.05)


rng = random.Random(21170)
same, dropped, named, kept_total = True, 0, 0, 0
for trial in range(120):
    pcb = board(rng)
    c = cfg(rng)
    cx, cy, h = rng.uniform(3, 37), rng.uniform(3, 37), rng.uniform(0.3, 2.5)
    box = (cx - h, cy - h, cx + h, cy + h)
    near = via_site_copper(pcb, c, PLANE, *box)
    dropped += len(pcb.segments) + len(pcb.vias) - len(near[0]) - len(near[1])
    kept_total += len(near[0]) + len(near[1])
    prot = set(rng.sample(range(1, 13), 4))
    for _ in range(40):
        x, y = rng.uniform(box[0], box[2]), rng.uniform(box[1], box[3])
        if rng.random() < 0.2:                          # the box's corners
            x, y = rng.choice((box[0], box[2])), rng.choice((box[1], box[3]))
        for p in (None, prot):
            want = find_via_position_blocker(x, y, pcb, c, PLANE, p, quiet=True)
            got = find_via_position_blocker(x, y, pcb, c, PLANE, p, quiet=True,
                                            copper=near)
            named += want is not None
            if got != want:
                same = False
                print(f'  trial {trial}: site ({x}, {y}) protected={p}: {got} != {want}')
                break
        if not same:
            break
    if not same:
        break
ok('1: every site names the same blocker over the kept rows', same)
ok('2: the cull drops rows, and the sites do find blockers',
   dropped > 50000 and named > 3000 and kept_total > 1000,
   f'{dropped} rows dropped, {kept_total} kept, {named} sites named a blocker')

# 3: rows just inside / just outside the reach of the box's corner (10, 10)
c = GridRouteConfig(track_width=0.2, clearance=0.15, via_size=0.45,
                    via_drill=0.2, grid_step=0.05)
bi = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'])
bi.board_bounds = (0.0, 0.0, 20.0, 20.0)
seg_reach = c.via_size / 2 + 0.2 / 2 + c.clearance
via_reach = c.via_size / 2 + 0.3 / 2 + c.clearance
segs = [Segment(start_x=10 + seg_reach - 1e-4, start_y=8.0, end_x=10 + seg_reach - 1e-4,
                end_y=10.0, width=0.2, layer='F.Cu', net_id=7),
        Segment(start_x=10 + seg_reach + 1e-4, start_y=8.0, end_x=10 + seg_reach + 1e-4,
                end_y=10.0, width=0.2, layer='F.Cu', net_id=8)]
vias = [Via(x=10.0, y=10 + via_reach - 1e-4, size=0.3, drill=0.15,
            layers=['F.Cu', 'B.Cu'], net_id=9),
        Via(x=10.0, y=10 + via_reach + 1e-4, size=0.3, drill=0.15,
            layers=['F.Cu', 'B.Cu'], net_id=10)]
edge = PCBData(board_info=bi, nets={i: Net(i, f'/N{i}') for i in range(7, 11)},
               footprints={}, vias=vias, segments=segs, pads_by_net={})
near = via_site_copper(edge, c, PLANE, 8.0, 8.0, 10.0, 10.0)
ok('3a: the rows just inside their reach of the corner are kept, the ones '
   'just outside dropped',
   [s.net_id for s in near[0]] == [7] and [v.net_id for v in near[1]] == [9],
   f'{[s.net_id for s in near[0]]} {[v.net_id for v in near[1]]}')
only_seg = PCBData(board_info=bi, nets=edge.nets, footprints={}, vias=[],
                   segments=segs, pads_by_net={})
ok('3b: ...and the corner site names the kept track, over the cull as over '
   'the board',
   find_via_position_blocker(10.0, 10.0, only_seg, c, PLANE, quiet=True,
                             copper=via_site_copper(only_seg, c, PLANE,
                                                    8.0, 8.0, 10.0, 10.0)) == 7
   == find_via_position_blocker(10.0, 10.0, only_seg, c, PLANE, quiet=True))
only_via = PCBData(board_info=bi, nets=edge.nets, footprints={}, vias=vias,
                   segments=[], pads_by_net={})
ok('3c: ...and the kept via',
   find_via_position_blocker(10.0, 10.0, only_via, c, PLANE, quiet=True,
                             copper=via_site_copper(only_via, c, PLANE,
                                                    8.0, 8.0, 10.0, 10.0)) == 9
   == find_via_position_blocker(10.0, 10.0, only_via, c, PLANE, quiet=True))


def vote_whole_board(pad, pcb_data, blocker_config, net_id, protected_net_ids,
                     exclude_net_ids, max_search_radius):
    """`_via_site_consensus_blocker` as it was: every site scans the board."""
    pours = set()
    votes = Counter()
    step = max(blocker_config.grid_step * 4, 0.2)
    r = min(1.2, max_search_radius) if max_search_radius > 0 else 1.2
    n = max(3, int(r / step))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            d = math.hypot(i, j) * step
            if d < 0.2 or d > r:
                continue
            x, y = pad.global_x + i * step, pad.global_y + j * step
            b = find_via_position_blocker(x, y, pcb_data, blocker_config, net_id,
                                          None, quiet=True)
            if b in pours:
                continue
            if b in protected_net_ids:
                b = find_via_position_blocker(x, y, pcb_data, blocker_config,
                                              net_id, protected_net_ids, quiet=True)
            if b is not None and b not in protected_net_ids and b not in exclude_net_ids:
                votes[b] += 1.0 / (0.3 + d)
    return votes.most_common(1)[0][0] if votes else None


agree, elected = True, 0
for trial in range(40):
    pcb = board(rng, n_seg=1500, n_via=300)
    c = cfg(rng)
    pad = Pad(component_ref='C1', pad_number='2', global_x=rng.uniform(4, 36),
              global_y=rng.uniform(4, 36), local_x=0.0, local_y=0.0, size_x=0.6,
              size_y=0.6, shape='rect', layers=['F.Cu'], net_id=PLANE,
              net_name='/P', pad_type='smd')
    pcb.pads_by_net = {PLANE: [pad]}
    prot = {PLANE} | set(rng.sample(range(2, 13), 3))
    excl = set(rng.sample(range(2, 13), 2))
    radius = rng.choice((0.0, 0.6, 1.2, 3.0))
    got = rdp._via_site_consensus_blocker(pad, pcb, c, PLANE, prot, excl, radius)
    want = vote_whole_board(pad, pcb, c, PLANE, prot, excl, radius)
    elected += want is not None
    if got != want:
        agree = False
        print(f'  trial {trial}: elected {got}, the whole-board vote {want}')
        break
ok('4: the vote elects what the whole-board vote elects',
   agree and elected >= 30, f'{elected}/40 votes elected a net')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
