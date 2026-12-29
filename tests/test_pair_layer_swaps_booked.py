#!/usr/bin/env python3
"""Every way a pair's stubs change layers notes them on their new layer.

`apply_diff_pair_layer_swaps` keeps, for the checks of the moves still to come,
which pair's stubs stand on which layer. The way to swap two pairs' layers was
written out once for the source ends, once for the target ends and twice for two
pairs that both need a via, and the last three noted the stubs' ends alone: their
tracks went on standing on the old layer for every later check. It is one
function now (`_PairSwaps.trade`).

  1. two pairs whose target stubs lie over each other;
  2. two pairs apart from each other that both need a via.

    python3 tests/test_pair_layer_swaps_booked.py
"""
import contextlib
import io
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(os.path.dirname(TESTS), 'py_router'), TESTS]
import layer_swap_optimization as lso                            # noqa: E402
from kicad_parser import Net, PCBData, Segment                   # noqa: E402
from routing_config import DiffPairNet, GridRouteConfig          # noqa: E402
from synth import make_pad                                       # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f' -- {detail}' if not ok else ''))
    if not ok:
        FAILS.append(name)


def scene(ends):
    """{pair name: ((layer, x), (layer, x))}, source and target end: a stub of 1 mm at each, from its pad -> what the swaps said and the two books."""
    segments, nets, pads, pairs, points = [], {}, {}, {}, {}
    for k, (name, two) in enumerate(ends.items()):
        ids = (2 * k + 1, 2 * k + 2)
        pairs[name] = DiffPairNet(base_name=name, p_net_id=ids[0], n_net_id=ids[1], p_net_name=f'{name}_P', n_net_name=f'{name}_N')
        for net_id, half, y in zip(ids, 'PN', (0.0, 0.4)):
            nets[net_id] = Net(net_id, f'{name}_{half}')
            pads[net_id] = [make_pad(net_id=net_id, x=x + 1, y=y, ref=f'U{k}', num=f'{half}{x}', net_name=nets[net_id].name,
                                     size_x=0.2, size_y=0.2, shape='rect', layers=(layer,)) for layer, x in two]
            segments += [Segment(start_x=x, start_y=y, end_x=x + 1, end_y=y, width=0.1, layer=layer, net_id=net_id) for layer, x in two]
        points[ids[0]] = [[(0, 0, 0, 0, LAYERS.index(layer), x, 0.0, x, 0.4)] for layer, x in two]
    pcb = PCBData(footprints={}, segments=segments, vias=[], nets=nets, board_info=None, pads_by_net=pads)
    config = GridRouteConfig()
    config.layers, config.track_width, config.clearance = LAYERS, 0.1, 0.1
    real = lso.get_diff_pair_endpoints, lso.validate_swap
    lso.get_diff_pair_endpoints = lambda _pcb, p, _n, _config: (*points[p], None)
    # (no pair may move alone: what is looked at is the swap of two)
    lso.validate_swap = lambda _p, _n, _layer, _stubs, _pcb, _config, swap_partner_name=None, **_k: (swap_partner_name is not None, 'alone')
    said = io.StringIO()
    try:
        with contextlib.redirect_stdout(said):
            moved, stubs, tips = lso.apply_diff_pair_layer_swaps(pcb, config, list(pairs.items()), pairs, True, [], [])
    finally:
        lso.get_diff_pair_endpoints, lso.validate_swap = real
    return moved, stubs, tips, said.getvalue()


def main():
    for what, ends, line in (
            ('1. target stubs over each other', {'A': (('In1.Cu', 0), ('In2.Cu', 20)), 'B': (('In2.Cu', 40), ('In1.Cu', 20))}, 'Target swap: A (In2.Cu->In1.Cu) <-> B (In1.Cu->In2.Cu)'),
            ('2. two pairs apart, each in need of a via', {'A': (('In1.Cu', 0), ('In2.Cu', 20)), 'B': (('In2.Cu', 40), ('In1.Cu', 60))}, 'Source swap: A (In1.Cu->In2.Cu) <-> B (In2.Cu->In1.Cu)')):
        print(what)
        moved, stubs, tips, said = scene(ends)
        if moved != 1 or line not in said:
            raise SystemExit(f'BROKEN TEST: that swap was not made ({moved})\n{said}')
        wrong = [f'{name} on {layer}, its track on {s.layer}' for layer, its in stubs.items() for name, segments in its for s in segments if s.layer != layer]
        check('each track is noted on the layer it lies on', not wrong, '; '.join(wrong))
        check('...and so are the tips', {layer: {n for n, _ in its} for layer, its in tips.items() if its} == {layer: {n for n, _ in its} for layer, its in stubs.items() if its},
              f'{ {l: [n for n, _ in i] for l, i in tips.items()} } against { {l: [n for n, _ in i] for l, i in stubs.items()} }')
    print(f"\n{'FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
