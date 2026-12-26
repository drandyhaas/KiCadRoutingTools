#!/usr/bin/env python3
"""A track end INSIDE its net's own filled copper shape is joined to it: the end-of-run dead-tail sweep keeps the leg.

A net-tagged filled shape that reaches none of its net's pads is an island the route step joins: it gives the island
a terminal for the run, in the shape's interior, and takes the terminal away before the end-of-run passes
(art_terminals). The sweep's dead-tail rule (`sweep_dangling_via_branches`) read the net's art by its strokes -- the
shape's outline -- so the leg that ended at the terminal, past the outline and away from every stroke, was a track end
joining nothing: it went, the shape shipped unjoined (KiCad: two unconnected items of one net), and the run's own
grade, which asks the pads, said the net was whole.

Rows, on `sweep_dangling_via_branches`:

  1. a leg from the trunk into a filled rectangle of the net, ending at its middle, is kept, and kept whole
  2. the same leg with no shape there is removed (the sweep's rule stands)
  3. the same leg under a filled rectangle on the OTHER layer is removed
  4. a leg ending inside a filled circle of the net is kept; one ending past its radius, inside the polygon that
     stands for the circle's box, is removed
  5. a leg ending inside an UNFILLED outline of the net (strokes, no interior) is removed

...and on `sweep_dead_ends`, which runs at the end of every routing pass:

  6. a leg by a via to one end of a drawn open line (a coil: its far end is free) is kept with its via, and so is
     the coil, though the leg is copper of an earlier step. The sweep unwound the coil stroke by stroke from its free
     end, as one dead spur, and took the leg along: a second pass opened what the first had joined
  7. with no coil there the leg past its via is removed, and so is a dead stub on the coil's own middle

    python3 tests/test_dead_tail_in_own_fill.py
"""
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import Pad, Segment, Net, PCBData, BoardInfo, Via   # noqa: E402
from pcb_modification import sweep_dangling_via_branches, sweep_dead_ends   # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def pad(ref, x, y):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0, local_y=0, size_x=1.0,
               size_y=1.0, shape='rect', layers=['F.Cu'], net_id=1, net_name='SIG', rotation=0.0)


def seg(x1, y1, x2, y2, layer='F.Cu', w=0.2):
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=w, layer=layer, net_id=1)


def shape(corners, layer='F.Cu', filled=True, circle=None):
    """The net's own copper shape as the parser gives it: its outline's strokes, one ring shared by all of them
    when it is filled, the true circle when it is one."""
    ring = [tuple(c) for c in corners]
    out = []
    for a, b in zip(ring, ring[1:] + ring[:1]):
        s = seg(a[0], a[1], b[0], b[1], layer=layer)
        s.graphic = True
        s.graphic_filled = filled
        s.graphic_ring = ring if filled else None
        s.graphic_circle = circle
        out.append(s)
    return out


def board(segs):
    b = PCBData(footprints={}, nets={1: Net(1, 'SIG')}, segments=list(segs), vias=[],
                board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu']),
                pads_by_net={1: [pad('A', 10, 10), pad('B', 30, 10)]})
    b.zones = []
    return b


def trunk():
    return [seg(10, 10, 20, 10), seg(20, 10, 30, 10)]


RECT = [(18.5, 13.0), (21.5, 13.0), (21.5, 15.0), (18.5, 15.0)]


def main():
    leg = seg(20, 10, 20, 14)                      # ends 1 mm from every stroke of RECT
    b = board(trunk() + shape(RECT) + [leg])
    rs, _rv = sweep_dangling_via_branches(b, {1})
    check('1. a leg ending in the middle of its net\'s filled rectangle is kept, whole',
          not rs and any(s is leg for s in b.segments) and (leg.end_x, leg.end_y) == (20, 14),
          f'{len(rs)} removed')

    leg = seg(20, 10, 20, 14)
    b = board(trunk() + [leg])
    rs, _rv = sweep_dangling_via_branches(b, {1})
    check('2. the same leg with no shape there is removed', rs == [leg], f'{len(rs)} removed')

    leg = seg(20, 10, 20, 14)
    b = board(trunk() + shape(RECT, layer='B.Cu') + [leg])
    rs, _rv = sweep_dangling_via_branches(b, {1})
    check('3. the same leg under a filled rectangle on the other layer is removed', rs == [leg], f'{len(rs)} removed')

    box = [(19.0, 13.0), (21.0, 13.0), (21.0, 15.0), (19.0, 15.0)]      # stands for a circle at (20, 14), r 1
    leg = seg(20, 10, 20, 14)
    b = board(trunk() + shape(box, circle=(20.0, 14.0, 1.0)) + [leg])
    rs, _rv = sweep_dangling_via_branches(b, {1})
    far = seg(20, 10, 20.8, 14.8)                  # inside the box, 1.13 mm from the centre
    b2 = board(trunk() + shape(box, circle=(20.0, 14.0, 1.0)) + [far])
    rs2, _rv = sweep_dangling_via_branches(b2, {1})
    check('4. an end inside a filled circle is kept; one past its radius is removed',
          not rs and rs2 == [far], f'{len(rs)} and {len(rs2)} removed')

    leg = seg(20, 10, 20, 14)
    b = board(trunk() + shape(RECT, filled=False) + [leg])
    rs, _rv = sweep_dangling_via_branches(b, {1})
    check('5. an end inside an unfilled outline is not joined: the tail goes',
          bool(rs) and not any(s is leg and (s.end_x, s.end_y) == (20, 14) for s in b.segments), f'{len(rs)} removed')

    def coil():
        turns = [(25, 14), (28, 14), (28, 20), (22, 20), (22, 15), (26, 15)]      # an open line, its far end free
        out = [seg(*p, *q, layer='B.Cu') for p, q in zip(turns, turns[1:])]
        for s in out:
            s.graphic = True
        return out

    leg = [seg(20, 10, 20, 14), seg(20, 14, 25, 14, layer='B.Cu')]
    via = Via(x=20, y=14, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=1)
    for drawn, stub, want in ((coil(), [], []), ([], [], leg[1:]), (coil(), [seg(28, 17, 31, 17, layer='B.Cu')], None)):
        b = board(trunk() + drawn + leg + stub)
        b.vias = [via]
        got = sweep_dead_ends([], b, {1})[2]
        want = stub if want is None else want
        check('6. a leg to one end of a drawn coil is kept, and the coil' if drawn and not stub else
              '7. with no coil there the leg past the via is removed' if not drawn else
              '   and of a stub on the coil and the leg, the stub',
              sorted(map(id, got)) == sorted(map(id, want)), f'{len(got)} removed, {len(want)} expected')
    print('PASS' if not FAILS else f'FAILED: {len(FAILS)}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
