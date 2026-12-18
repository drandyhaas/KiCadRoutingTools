#!/usr/bin/env python3
"""A net the route step's plan left with no route of its own is asked for its way with the plan's routes standing
(net_rescue.route_boxed_first).

  python3 tests/test_boxed_way_among_plan.py

The run lays the plan's routes before it searches, and no lap rips one. So a way a net has on the board alone is no
way at its turn when a planned route stands on it, and asked before the plan's routes are on the board, such a net
was left to the search and shipped open.

The board, one copper layer, 20 x 10 mm: a foreign wall crosses it at x = 10, edge to edge, with one gap a single track
passes. Net A has a pad each side of the wall, its straight way through the gap. Net B's two pads stand 1 mm apart
west of the wall; its planned route (`keep`) runs from one round a loop whose far leg passes in front of the gap,
closer to the wall than any track and its clearance fit, and back to the other: with it standing A has no way at
any grid or size, and B has a straight way of its own. Net C has two pads in the open.

1. A is joined first, at the run's own grid: its way exists only without B's planned route;
2. ...B's planned route gives way to it, and B is joined here by a way of its own;
3. C, with a way among the plan's routes, has it kept: joined here, at the run's own grid;
4. the board laid as the run lays it (the results, and the planned routes that did not give way) joins A, B and C,
   and no net's copper there stands within the clearance of another's;
5. route_boxed_first leaves the board as it found it.

Checks 1 to 4 fail on a tree that asks for the way before the plan's routes are on the board and leaves a net that
has one there to the search; 5 is a control.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo                                        # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                  # noqa: E402

import net_rescue                                                         # noqa: E402
from rip_restore import conflict_owner_ids                                # noqa: E402

A, B, C, WALL = 1, 2, 3, 4
TRACK, CLEAR, STEP = 0.15, 0.15, 0.1
COPPER = 'F.Cu'                                          # the synthetic board's one copper layer
WALL_X, WALL_W, GAP_Y, GAP = 10.0, 0.2, 4.0, 0.6        # the wall's centre line, width; the gap's centre, clear width
LEG_X = WALL_X - WALL_W / 2 - CLEAR - TRACK / 2 - 0.015  # B's far leg: its clearance to the wall and 15 um more
BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board():
    """the board of the module's text -> (pcb, {B: its planned route as the plan hands it on})"""
    bi = BoardInfo(layers={0: COPPER}, copper_layers=[COPPER], board_bounds=(0.0, 0.0, 20.0, 10.0))

    def pad(net, name, x, y, ref):
        return make_pad(net, x, y, ref=ref, num='1', net_name=name, size_x=0.3, size_y=0.3, layers=(COPPER,))
    pads = {A: [pad(A, 'A', 1.0, GAP_Y, 'U1'), pad(A, 'A', 19.0, GAP_Y, 'U2')],
            B: [pad(B, 'B', 8.0, 1.5, 'U3'), pad(B, 'B', 9.0, 1.5, 'U4')],
            C: [pad(C, 'C', 2.0, 8.0, 'U5'), pad(C, 'C', 6.0, 8.0, 'U6')], WALL: []}
    nets = {A: make_net(A, 'A'), B: make_net(B, 'B'), C: make_net(C, 'C'), WALL: make_net(WALL, 'W')}
    end = GAP / 2 + WALL_W / 2                          # the wall's centre line ends this far from the gap's centre
    walls = [make_seg(WALL_X, -1.0, WALL_X, GAP_Y - end, net_id=WALL, width=WALL_W, layer=COPPER),
             make_seg(WALL_X, GAP_Y + end, WALL_X, 11.0, net_id=WALL, width=WALL_W, layer=COPPER)]
    loop = [(8.0, 1.5), (8.0, 5.0), (LEG_X, 5.0), (LEG_X, 2.5), (9.0, 1.5)]
    planned = {B: {'new_segments': [make_seg(x1, y1, x2, y2, net_id=B, width=TRACK, layer=COPPER)
                                    for (x1, y1), (x2, y2) in zip(loop, loop[1:])], 'new_vias': []}}
    return make_pcb(nets=nets, segments=walls, pads_by_net=pads, board_info=bi), planned


def cfg():
    c = GridRouteConfig()
    c.layers = [COPPER]
    c.grid_step = STEP
    c.clearance = CLEAR
    c.track_width = TRACK
    c.via_size = 0.5
    c.via_drill = 0.3
    return c


pcb, planned = board()
config = cfg()
before = (sorted(id(s) for s in pcb.segments), sorted(id(v) for v in pcb.vias))
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    first, gave = net_rescue.route_boxed_first(pcb, config, [A, C], keep=planned)
log = buf.getvalue()
after = (sorted(id(s) for s in pcb.segments), sorted(id(v) for v in pcb.vias))


def grid_of(name):
    """the grid route_boxed_first says it routed net `name` first at (None: it did not)"""
    import re
    m = re.search(r'Routed first at grid ([0-9.]+): ' + re.escape(name) + r' \(', log)
    return float(m.group(1)) if m else None


check('1. A is joined first, at the run\'s own grid: its way exists only without B\'s planned route',
      A in first and grid_of('A') == STEP,
      f'results for {sorted(first)}; ' + next((ln.strip() for ln in log.splitlines() if 'Routed first' in ln
                                              and ': A (' in ln), '(A not routed first)'))
check('2. ...B\'s planned route gives way to it, and B is joined here by a way of its own',
      B in gave and B in first, f'gave {sorted(gave)}, results for {sorted(first)}')
check('3. C, with a way among the plan\'s routes, has it kept: joined here, at the run\'s own grid',
      C in first and grid_of('C') == STEP, f'results for {sorted(first)}')
laid = {n: r for n, r in planned.items() if n not in gave}
laid.update(first)
for r in laid.values():
    pcb.segments.extend(r['new_segments'])
    pcb.vias.extend(r.get('new_vias') or ())
pcb._copper_epoch = getattr(pcb, '_copper_epoch', 0) + 1
parts = {n: net_rescue._net_component_info(pcb, n)[0] for n in (A, B, C)}
foes = {n: sorted(conflict_owner_ids(pcb, config, {n}, r['new_segments'], r.get('new_vias') or ()))
        for n, r in laid.items()}
check('4. the board laid as the run lays it joins A, B and C, and no net\'s copper stands within another\'s clearance',
      all(v == 1 for v in parts.values()) and not any(foes.values()), f'parts {parts}, conflicts {foes}')
check('5. route_boxed_first leaves the board as it found it', before == after,
      f'{len(before[0])} -> {len(after[0])} tracks, {len(before[1])} -> {len(after[1])} vias')
if BAD:
    print(log)
print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
