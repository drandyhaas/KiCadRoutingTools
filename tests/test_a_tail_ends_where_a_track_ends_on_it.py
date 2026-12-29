#!/usr/bin/env python3
"""A loose piece of track is cut back to the net's track that ends on it, a hair beside its middle as well (pull_straight.cut_tails).

  python3 tests/test_a_tail_ends_where_a_track_ends_on_it.py

A track 0.1 mm wide comes from a pad and runs up to a loose end. Another of the net, 0.2 mm wide, ends on it 0.033 mm above the
corner and 0.005 mm beside its middle line. The loose part above goes. What is left has to reach the wide track's end: cut away
whole, two ends lay side by side, a soft joint to our own check, for which a chain throws a straightened board away.

1. BESIDE, 0.005 mm off the middle; 2. ON the middle line, as ever; 3. FAR, with nothing on it: the piece goes whole.

And a track that crosses another of the net and runs on, both 0.1 mm wide: 4. its end 0.1 mm beside the other's middle, where the two just TOUCH: no joint, to
KiCad neither, and it is cut back to the crossing; 5. 0.099 mm beside it, IN the other's copper by a micrometre: a joint, and it stays. (kicad-cli 10.0.6
counts from a nanometre on; on a grid of 0.05 mm just touching is no rare case.)"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from connectivity import COINCIDENCE_TOL  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment  # noqa: E402
from pcb_modification import _soft_joint_pairs  # noqa: E402
from pull_straight import cut_tails  # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def cut(off):
    """the net's tracks after the tail is cut, the wide one ending OFF beside its middle line; None: none ends on it, and its pad is reached from the corner"""
    pad = lambda ref, x, y: Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=0.5, size_y=0.5, shape='rect',   # noqa: E731
                                layers=['F.Cu'], net_id=1, net_name='A', drill=0)
    ps = [pad('U1', -2.0, 2.0), pad('U2', -3.0, -0.033)]
    seg = lambda *a, w=0.1: Segment(*a, w, 'F.Cu', 1)                                                       # noqa: E731
    its = [seg(-2.0, 2.0, 0.0, 0.0), seg(0.0, 0.0, 0.0, -0.528)] + ([seg(-off, -0.033, -3.0, -0.033, w=0.2)] if off is not None else [seg(0.0, 0.0, -3.0, 0.0)])
    pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu']), nets={1: Net(1, 'A', ps)}, footprints={}, vias=[], segments=its,
                  pads_by_net={1: ps})
    cut_tails(pcb, {1}, {id(s): s for s in its})
    return pcb.segments, len(_soft_joint_pairs(pcb.segments, [], ps, COINCIDENCE_TOL)), [(s.start_x, s.start_y, s.end_x, s.end_y) for s in pcb.segments]


def past(over):
    """the far end of the track that runs up from its pad to the net's other track and OVER mm past its middle, once tails are cut"""
    pad = lambda ref, x, y: Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=0.5, size_y=0.5, shape='rect',   # noqa: E731
                                layers=['F.Cu'], net_id=1, net_name='A', drill=0)
    ps = [pad('U1', -2.0, 0.0), pad('U2', 3.0, 0.0), pad('U3', 1.0, -2.0)]
    its = [Segment(-2.0, 0.0, 3.0, 0.0, 0.1, 'F.Cu', 1), Segment(1.0, -2.0, 1.0, over, 0.1, 'F.Cu', 1)]
    pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu']), nets={1: Net(1, 'A', ps)}, footprints={}, vias=[], segments=its,
                  pads_by_net={1: ps})
    cut_tails(pcb, {1}, {id(s): s for s in its})
    return [max(s.start_y, s.end_y) for s in pcb.segments if min(s.start_y, s.end_y) < -1]


def main():
    for what, over, end in (('4. an end that just touches the track it crossed is cut back to it', 0.1, 0.0), ('5. one that lies in its copper by a micrometre stays', 0.099, 0.099)):
        check(what, past(over) == [end], past(over))
    for what, off, tracks in (('1. it ends where the other ends in its copper', 0.005, 3), ('2. it ends where the other ends on its middle line', 0.0, 3), ('3. with nothing on it, it goes whole', None, 2)):
        segs, soft, said = cut(off)
        low = min(min(s.start_y, s.end_y) for s in segs)
        check(what, len(segs) == tracks and not soft and low > -0.04, f'{soft} soft joint(s), {said}')
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
