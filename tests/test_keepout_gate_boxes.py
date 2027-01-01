#!/usr/bin/env python3
"""The keep-out gate's look at the boxes (check_drc.copper_keepout_gate) changes no answer.

The gate asks of each track or via a pass would lay whether a keep-out forbids it, and looks first at which keep-outs' boxes
the item's box meets: a row of edge fingers alone is hundreds of them, and a run asks tens of thousands of times. On random
boards of rule areas and net-filtered keep-outs (some with a clearance, one that bans a whole layer) it gives the reason that
asking every keep-out gives.

A large pad has tens of thousands of cells a track may end in. Asked about all of them at once (`track_ends_refused`) the
gate refuses those that it refuses one by one, and it makes each rule area's region once, however often it is asked (#2345).

    python3 tests/test_keepout_gate_boxes.py
"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from synth import make_net, make_pcb, make_seg, make_via            # noqa: E402
from kicad_parser import BoardInfo                                  # noqa: E402
import check_drc                                                    # noqa: E402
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
good = not differ and refused > 200

made, real = [], check_drc._keepout_region
check_drc._keepout_region = lambda ko: made.append(id(ko)) or real(ko)
ends = shut = other = by_net = 0
for case in range(60):
    def some(name, most, **kw):
        """areas over the 3 x 3 mm that are asked about: some with a hole, some off the layer, some that bind one net"""
        out = []
        for i in range(rng.randrange(0, most)):
            x, y, r = rng.uniform(0, 3), rng.uniform(0, 3), rng.uniform(.1, .8)
            ring = [(x + r, y), (x, y + r), (x - r, y), (x, y - r)]
            hole = [[(x + (a - x) / 2, y + (b - y) / 2) for a, b in ring]] if rng.random() < .4 else []
            out.append(dict(area(name=f'{name}{i}', polygon=ring, holes=hole, tracks_allowed=rng.random() < .1,
                                 layers={rng.choice(('F.Cu', 'F.Cu', 'B.Cu', '*.Cu'))}), **kw))
        return out

    netko = some('k', 5, nets=['A'], clearance=rng.choice((0, .2)))
    if case % 10 == 0:
        netko.append(dict(layer_ban=True, layers={'B.Cu'}, name='the layer', nets=['B'], tracks_allowed=False))
    pcb = make_pcb(nets={1: make_net(1, 'A'), 2: make_net(2, 'B')},
                   board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0, 0, 3, 3)))
    pcb.board_info.keepouts = some('p', 5) + some('f', 3, finger_band=rng.choice(('column', 'tail')), nets=['B'])
    gate = copper_keepout_gate(pcb, netko)
    if gate is None:
        continue
    # (half the width is a whole number of steps, so that discs touch an edge here and there)
    xs, ys = zip(*((a * .1, b * .1) for a in range(31) for b in range(31)))
    made.clear()
    got = {}
    for layer in ('F.Cu', 'B.Cu'):
        for net in (1, 2):
            one = [bool(gate([make_seg(x, y, x, y, layer=layer, net_id=net, width=.2)])) for x, y in zip(xs, ys)]
            got[layer, net] = gate.track_ends_refused(layer, xs, ys, .2, net).tolist()
            ends, shut = ends + len(one), shut + sum(one)
            other += sum(a != b for a, b in zip(one, got[layer, net]))
    by_net += got['F.Cu', 1] != got['F.Cu', 2]
    if len(made) != len(set(made)):
        other += 1
        print(f'case {case}: a region was made {len(made)} times for {len(set(made))} areas')
check_drc._keepout_region = real
print(f'{ends} track ends asked at once, {shut} refused, {other} answers that differ from one by one; '
      f'{by_net} boards where the net matters')
good = good and not other and ends // 20 < shut < ends and by_net > 5

print('PASS' if good else 'FAIL')
sys.exit(0 if good else 1)
