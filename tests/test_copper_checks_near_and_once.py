#!/usr/bin/env python3
"""Two checks of new copper that walked the whole board for every piece.

THE GRAZE CHECK of a pair's copper (`_connector_grazes_foreign_copper`) measured
each new piece against every pad, via and track of the board: most of what a
hybrid's assembly cost. It asks for the ones near the piece now (`_Near`).

  1. with far-reaching values about -- a pad with a clearance of its own, a net
     class, a layer rule -- it gives the answer it gives when every item is
     looked at, the same first item for the same piece;
  2. it looks at a small part of them.

THE KEEP-OUT GATE every laid path asks (`_keepout_gate`) was built anew each
time from all keep-outs of the board.

  3. it is built once, and again when the board has other keep-outs;
  4. a view of a part of the board gets its own.

    python3 tests/test_copper_checks_near_and_once.py
"""
import copy
import math
import os
import random
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, TESTS)

import diff_pair_routing as routing                            # noqa: E402
import single_ended_routing                                    # noqa: E402
from kicad_parser import BoardInfo, Segment, Via               # noqa: E402
from net_keepouts import attach                                # noqa: E402
from routing_config import GridRouteConfig                     # noqa: E402
from synth import make_net, make_pad, make_pcb                 # noqa: E402

FAILS = []
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
P, N = 1, 2


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail != '' else ''}")
    if not ok:
        FAILS.append(label)


def board(rnd):
    """a board of 60 x 60 mm with 150 pads, 150 vias and 300 tracks of 30 nets strewn over it"""
    at = lambda: (rnd.uniform(0, 60), rnd.uniform(0, 60))                                 # noqa: E731
    pads = {n: [] for n in range(1, 31)}
    for k in range(150):
        n = rnd.randint(1, 30)
        pads[n].append(make_pad(n, *at(), ref=f'U{k}', num='1', net_name=f'/{n}', size_x=rnd.choice([.3, 1.5]), size_y=.3,
                                layers=[rnd.choice(LAYERS)]))
        if rnd.random() < .05:
            pads[n][-1].local_clearance = 2.0
    vias = [Via(*at(), .45, .2, ['F.Cu', 'B.Cu'], rnd.randint(1, 30)) for _ in range(150)]
    tracks = []
    for _ in range(300):
        x, y = at()
        a = rnd.uniform(0, 2 * math.pi)
        tracks.append(Segment(x, y, x + 6 * math.cos(a), y + 6 * math.sin(a), .1, rnd.choice(LAYERS), rnd.randint(1, 30)))
    return make_pcb(nets={n: make_net(n, f'/{n}') for n in pads}, segments=tracks, vias=vias, pads_by_net=pads,
                    board_info=BoardInfo(layers=dict(enumerate(LAYERS)), copper_layers=LAYERS, board_bounds=(0, 0, 60, 60)))


rnd, looked, every, grazes, same = random.Random(3), 0, 0, 0, 0
near = routing._Near.of


def counted(self, seg):
    global looked, every
    got = near(self, seg)
    looked, every = looked + len(got), every + len(self.items)
    return got


for k in range(120):
    pcb = board(rnd)
    config = GridRouteConfig(track_width=.1, clearance=.1, layers=LAYERS, net_clearances={7: 1.5} if k % 2 else {},
                             layer_clearances={'In1.Cu': .6} if k % 3 else {})
    pieces = []
    for _ in range(3):
        x, y = rnd.uniform(0, 60), rnd.uniform(0, 60)
        pieces.append(Segment(x, y, x + .7, y + rnd.choice([0, .7]), .1, rnd.choice(LAYERS), rnd.choice([P, N])))
    got = []
    for of in (counted, lambda self, _seg: self.items):
        routing._Near.of = of
        got.append(routing._connector_grazes_foreign_copper(pieces, pcb, P, N, config))
    routing._Near.of = near
    a, b = got
    grazes += a is not None
    same += (a is None and b is None) or (None not in (a, b) and a[0] == b[0] and a[1] is b[1] and a[2] is b[2] and a[3] == b[3])
check('1. the answer it gives when it looks at every item', same == 120, f'{same} of 120, {grazes} with a graze')
check('... of both kinds', 20 < grazes < 100, grazes)
check('2. a small part of them', looked < .1 * every, f'{looked} of {every}')

pcb = board(rnd)
square = lambda x: dict(polygon=[(x, 0), (x + 1, 0), (x + 1, 1), (x, 1)], layers=['F.Cu'], tracks_allowed=False, vias_allowed=True, name=f'at {x}')     # noqa: E731
gate = single_ended_routing._keepout_gate
check('3. none on a board without keep-outs', gate(pcb) is None)
pcb.board_info.keepouts = [square(0)]
one = gate(pcb)
check('3. one for a board that has some, and the same one again', one is not None and gate(pcb) is one)
track = lambda x: [Segment(x, .5, x + 1, .5, .1, 'F.Cu', P)]                              # noqa: E731
check('3. it turns down what lies in one', bool(one(segments=track(0))) and not one(segments=track(5)))
pcb.board_info.keepouts = [square(5)]
two = gate(pcb)
check('3. another when the board has others', two is not one and bool(two(segments=track(5))) and not two(segments=track(0)))
pcb.board_info.keepouts.append(square(0))
check('3. ... or one more', bool(gate(pcb)(segments=track(0))))
attach(pcb, [dict(square(9), nets={P}, kinds={'track'})])
three = gate(pcb)
attach(pcb, None)
check('3. ... or those of some nets only', three is not two and gate(pcb) is not three)
view = copy.copy(pcb)
view.board_info = copy.copy(pcb.board_info)        # (as plane_pad_tap.make_local_window: its own bounds and keep-outs)
check("4. a view's own, and the board's still its own", gate(view) is not None and gate(view) is not gate(pcb) and gate(pcb) is gate(pcb))

print('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED')
sys.exit(bool(FAILS))
