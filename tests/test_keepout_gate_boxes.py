#!/usr/bin/env python3
"""The keep-out gate's look at the boxes (check_drc.copper_keepout_gate) changes no answer.

The gate asks of each track or via a pass would lay whether a keep-out forbids it, and looks first at which keep-outs' boxes
the item's box meets: a row of edge fingers alone is hundreds of them, and a run asks tens of thousands of times. On random
boards of rule areas and net-filtered keep-outs (some with a clearance, one that bans a whole layer) it gives the reason that
asking every keep-out gives.

    python3 tests/test_keepout_gate_boxes.py
"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from synth import make_net, make_pcb, make_seg, make_via            # noqa: E402
from kicad_parser import BoardInfo                                  # noqa: E402
from check_drc import copper_keepout_gate, keepout_refusal          # noqa: E402
from net_keepouts import audit_items                                # noqa: E402

rng = random.Random(5)
FAILS = []


def area(**kw):
    x, y, w, h = rng.uniform(0, 40), rng.uniform(0, 20), rng.uniform(.2, 3), rng.uniform(.2, 3)
    return dict(dict(polygon=[(x, y), (x + w, y), (x + w, y + h), (x, y + h)], layers={'F.Cu'}, tracks_allowed=False,
                     vias_allowed=rng.random() < .5, holes=[]), **kw)


def every(pcb, netko, segs, vias):
    """the reason with no look at a box"""
    why = keepout_refusal(pcb, segs, vias)
    if why:
        return why
    for ko, kind, item in audit_items(pcb, segs, vias, netko):
        return f"{kind} of {pcb.nets[item.net_id].name} would enter net-filtered keep-out {ko.get('name') or '(unnamed)'}"
    return ''


asked = refused = differ = 0
for case in range(80):
    netko = [area(name=f'k{case}.{i}', nets=['A'], clearance=rng.choice((0, .2)))
             for i in range(rng.randrange(0, 40))]
    if case % 5 == 0:
        netko.append(dict(layer_ban=True, layers={'B.Cu'}, name='the layer', nets=['B'], tracks_allowed=False))
    pcb = make_pcb(nets={1: make_net(1, 'A'), 2: make_net(2, 'B')},
                   board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0, 0, 40, 20)))
    pcb.board_info.keepouts = [area() for _ in range(rng.randrange(0, 8))]
    gate = copper_keepout_gate(pcb, netko)
    if gate is None:
        differ += bool(netko or pcb.board_info.keepouts)
        continue
    for _ in range(50):
        x, y = rng.uniform(0, 40), rng.uniform(0, 20)
        segs = [make_seg(x, y, x + rng.uniform(-2, 2), y + rng.uniform(-2, 2), layer=rng.choice(('F.Cu', 'B.Cu')),
                         net_id=rng.choice((1, 2)), width=.2) for _ in range(rng.choice((0, 1, 1, 3)))]
        vias = [make_via(x, y, net_id=rng.choice((1, 2)))] if rng.random() < .3 else []
        want = every(pcb, netko, segs, vias) if segs or vias else ''
        got = gate(segs, vias)
        asked, refused, differ = asked + 1, refused + bool(want), differ + (got != want)
print(f'{asked} asked, {refused} refused, {differ} answers that differ')
print('PASS' if not differ and refused > 200 else 'FAIL')
sys.exit(0 if not differ and refused > 200 else 1)
