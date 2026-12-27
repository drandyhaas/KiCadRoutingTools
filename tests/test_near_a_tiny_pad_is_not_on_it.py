#!/usr/bin/env python3
"""A track that ends beside a tiny pad does not join it (check_connected.check_net_connectivity).

  python3 tests/test_near_a_tiny_pad_is_not_on_it.py

Ends that stood within 0.1 mm of a pad's centre, in x and in y, were joined to it whatever its copper. A net tie's pads are
0.127 mm across: a track's end 0.098 and 0.076 mm beside the centre of one stands 0.01 mm off its copper. The check called
the net whole, the router did not join it, and KiCad found it open. Pinned here:

1. that end does not join a round pad, nor a roundrect one whose corners meet (ratio 0.5);
2. an end whose cap overlaps the pad's copper does, by 1 um too, and so does one inside it;
3. on a rectangle of the same size the same end does join: its corner reaches farther;
4. a terminal with no outline (a stub's end point) is still joined by nearness;
5. so is a real pad, by an end the thinnest track there is (0.0762 mm) would reach it from: the clean-up at a run's end asks
   with its tracks made thin, and takes the bit from such an end to the pad's middle for what it is, of no use.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from check_connected import check_net_connectivity  # noqa: E402
from kicad_parser import Pad, Segment  # noqa: E402

FAILS = []
SIZE, WIDTH = 0.127, 0.1


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def pad(ref, x, y, shape, ratio=0.0, size=SIZE):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=size, size_y=size,
               shape=shape, layers=['F.Cu'], net_id=1, net_name='N', roundrect_rratio=ratio)


def joined(shape, dx, dy, ratio=0.0, size=SIZE, width=WIDTH):
    """is a pad at the origin joined by a track that comes from a second pad and ends at (dx, dy)"""
    far = pad('R1', -5.0, dy, 'rect', size=0.6)
    s = Segment(start_x=-5.0, start_y=dy, end_x=dx, end_y=dy, width=width, layer='F.Cu', net_id=1)
    return check_net_connectivity(1, [s], [], [pad('NT1', 0.0, 0.0, shape, ratio, size), far])['connected']


def main():
    for shape, ratio in (('circle', 0.0), ('roundrect', 0.5)):
        check(f'{shape}: an end beside it, 0.01 mm off its copper, is no joint', not joined(shape, -0.098, -0.076, ratio))
        r = SIZE / 2 + WIDTH / 2
        check(f'{shape}: an end whose cap overlaps it by 1 um is one', joined(shape, -(r - 1e-3), 0.0, ratio))
        check(f'{shape}: one that only touches it is none', not joined(shape, -r, 0.0, ratio))
        check(f'{shape}: an end on it is one', joined(shape, -0.02, 0.01, ratio))
    check("rect: the same end as the first reaches its corner", joined('rect', -0.098, -0.076))
    check('a terminal with no outline is joined by nearness', joined('', -0.098, -0.076, size=0.0))
    for off, want in ((0.037, True), (0.040, False)):
        check(f"a track made thin that ends {off} mm off the pad: {'joined' if want else 'not joined'}",
              joined('rect', -(0.05 + off), 0.0, size=0.1, width=0.02) is want)
    print(f"\n{'ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + ', '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
