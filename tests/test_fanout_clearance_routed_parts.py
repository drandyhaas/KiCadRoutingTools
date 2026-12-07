#!/usr/bin/env python3
"""place_fanout_clearance: a part a track DEAD-ENDS on is not moved.

The pass moves passives off foreign copper and toward same-net balls, and
leaves every track where it was. A part with a track of its own net ending on
one of its pads, and nothing else holding that end -- a lane's end, a pull-up
joined to its lane -- moved 0.8 mm and left that track's end on no copper:
the net open, its copper laid.

`routed_refs` names those parts; `_Repair` and `movable_cap_refs` take them
out of the movers.

  1. a track of the pad's own net whose end on the pad nothing else shares:
     the part is named; at either end of the track; two stacked copies of
     that track are still one dead end;
  2. NOT named: a track of another net ending there, a track of the net
     ending off the pad, one ending on the pad's place on another layer, a
     track that only passes over the pad, a via on the pad (the pass itself
     pulls a pad onto a via of its net);
  3. NOT named either, because the copper stays joined where the part leaves
     it: an end at a via of the net in the pad (a fanout's dog-bone), an
     interior vertex of a polyline across the pad, a T onto another track;
  4. the pad's REAL copper on that layer: a round pad's bounding-box corner
     is off it, a tilted pad's long axis is on it; a through-hole pad is on
     every layer, and a drilled pad declaring `F&B.Cu` on its front and back;
  5. the step's own list of the parts it moves (movable_cap_refs): a cap
     beside a ball array is on it, off it once a track of its net dead-ends
     on its pad, and on it again when that track ends at a via in the pad.
"""
import os
import sys
import unittest
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_placer', 'py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import BoardInfo                                  # noqa: E402
from synth import make_pad, make_pcb, make_seg, make_via            # noqa: E402
from placement.fanout_clearance import movable_cap_refs, routed_refs  # noqa: E402


def _board(segments=(), vias=(), layers=('F.Cu',), drill=0.0, shape='rect', size=(0.4, 0.4),
           rect_rotation=0.0):
    p1 = make_pad(1, 2.0, 2.0, ref='R1', num='1', net_name='A', size_x=size[0], size_y=size[1],
                  layers=layers, drill=drill, pad_type='thru_hole' if drill else 'smd', shape=shape,
                  rect_rotation=rect_rotation)
    p2 = make_pad(2, 3.0, 2.0, ref='R1', num='2', net_name='B', size_x=0.4, size_y=0.4)
    fps = {'R1': SimpleNamespace(reference='R1', layer='F.Cu', x=2.5, y=2.0, rotation=0.0, pads=[p1, p2])}
    bi = BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 6.0, 6.0))
    return make_pcb(board_info=bi, footprints=fps, segments=list(segments), vias=list(vias), zones=[])


class TestAPartATrackEndsOn(unittest.TestCase):
    def test_named_at_either_end_of_the_track(self):
        self.assertEqual(routed_refs(_board([make_seg(2.1, 2.0, 2.0, 5.0, net_id=1)])), {'R1'})
        self.assertEqual(routed_refs(_board([make_seg(2.0, 5.0, 2.1, 2.1, net_id=1)])), {'R1'})

    def test_two_copies_of_a_dead_end_are_one_dead_end(self):
        seg = (2.1, 2.0, 2.0, 5.0)
        self.assertEqual(routed_refs(_board([make_seg(*seg, net_id=1), make_seg(*seg, net_id=1)])),
                         {'R1'})

    def test_the_end_of_a_polyline_is_a_dead_end(self):
        # (its other segments share the vertex OFF the pad; the end on it is free)
        segs = [make_seg(2.0, 5.0, 2.5, 4.0, net_id=1), make_seg(2.5, 4.0, 2.05, 2.0, net_id=1)]
        self.assertEqual(routed_refs(_board(segs)), {'R1'})

    def test_not_named(self):
        for what, kw in (
                ('a track of another net ending on the pad', dict(segments=[make_seg(2.0, 2.0, 2.0, 5.0, net_id=2)])),
                ('a track of the net ending off the pad', dict(segments=[make_seg(2.4, 2.0, 2.0, 5.0, net_id=1)])),
                ('one ending at the pad on another layer',
                 dict(segments=[make_seg(2.0, 2.0, 2.0, 5.0, net_id=1, layer='B.Cu')])),
                ('a track that only passes over the pad', dict(segments=[make_seg(2.0, 1.0, 2.0, 5.0, net_id=1)])),
                ('a via on the pad', dict(vias=[make_via(2.0, 2.0, net_id=1)])),
                ('no copper at all', {})):
            with self.subTest(what):
                self.assertEqual(routed_refs(_board(**kw)), set())

    def test_shared_ends_are_no_tie(self):
        for what, kw in (
                ('an end at a via of the net in the pad (a dog-bone)',
                 dict(segments=[make_seg(2.0, 2.0, 2.0, 5.0, net_id=1)], vias=[make_via(2.0, 2.0, net_id=1)])),
                ('an end inside the copper of a via of the net, off its centre',
                 dict(segments=[make_seg(2.1, 2.0, 2.0, 5.0, net_id=1, width=0.1)],
                      vias=[make_via(2.0, 2.0, net_id=1, size=0.3)])),
                ('an interior vertex of a polyline across the pad',
                 dict(segments=[make_seg(2.0, 5.0, 2.05, 2.05, net_id=1),
                                make_seg(2.05, 2.05, 2.0, 0.5, net_id=1)])),
                ('a T onto another track of the net across the pad',
                 dict(segments=[make_seg(2.0, 0.5, 2.0, 3.5, net_id=1),
                                make_seg(2.0, 2.05, 0.5, 2.05, net_id=1)]))):
            with self.subTest(what):
                self.assertEqual(routed_refs(_board(**kw)), set())

    def test_a_via_of_another_net_shares_nothing(self):
        kw = dict(segments=[make_seg(2.0, 2.0, 2.0, 5.0, net_id=1)], vias=[make_via(2.0, 2.0, net_id=2)])
        self.assertEqual(routed_refs(_board(**kw)), {'R1'})

    def test_a_through_hole_pad_is_on_every_layer(self):
        seg = make_seg(2.0, 2.0, 2.0, 5.0, net_id=1, layer='B.Cu')
        self.assertEqual(routed_refs(_board([seg], layers=('*.Cu', '*.Mask'), drill=0.3)), {'R1'})

    def test_a_drilled_pad_declaring_front_and_back(self):
        # (`F&B.Cu` is KiCad's front-and-back token: no `*.Cu`, no `B.Cu` in
        # the list, and still copper on B.Cu)
        seg = make_seg(2.0, 2.0, 2.0, 5.0, net_id=1, layer='B.Cu')
        self.assertEqual(routed_refs(_board([seg], layers=('F&B.Cu', '*.Mask'), drill=0.3)), {'R1'})

    def test_the_pads_real_copper(self):
        # a ROUND pad: its bounding box's corner is off its copper
        corner = make_seg(2.18, 2.18, 2.0, 5.0, net_id=1, width=0.05)
        self.assertEqual(routed_refs(_board([corner], shape='circle')), set())
        self.assertEqual(routed_refs(_board([make_seg(2.1, 2.0, 2.0, 5.0, net_id=1, width=0.05)],
                                            shape='circle')), {'R1'})
        # a 1.0 x 0.2 pad TILTED 45 degrees: one diagonal is its long axis,
        # the other is off it, and neither is inside the axis box
        d = 0.4 / 2 ** 0.5
        hits = [routed_refs(_board([make_seg(2.0 + d, 2.0 + sy * d, 2.0, 5.0, net_id=1, width=0.05)],
                                   size=(1.0, 0.2), rect_rotation=45.0)) for sy in (1, -1)]
        self.assertEqual(sorted(len(h) for h in hits), [0, 1], hits)


def _cap_by_array(track, via=False):
    """A 6x6 ball array at (10, 10), 0.8 mm pitch, and C1 beside it; with
    TRACK a track of C1.1's net ends on that pad, and with VIA at a via of
    that net there."""
    balls = []
    for i in range(6):
        for j in range(6):
            lx, ly = (i - 2.5) * 0.8, (j - 2.5) * 0.8
            balls.append(make_pad(10 + i * 6 + j, 10 + lx, 10 + ly, ref='U1', num=f'{"ABCDEF"[j]}{i + 1}',
                                  net_name=f'N{i}{j}', size_x=0.4, size_y=0.4, shape='circle',
                                  local_x=lx, local_y=ly))
    u1 = SimpleNamespace(reference='U1', footprint_name='Package_BGA:BGA-36_6x6_4.8x4.8mm', layer='F.Cu',
                         x=10.0, y=10.0, rotation=0.0, pads=balls)
    p1 = make_pad(1, 13.4, 10.0, ref='C1', num='1', net_name='A', size_x=0.3, size_y=0.4, local_x=-0.3)
    p2 = make_pad(2, 14.0, 10.0, ref='C1', num='2', net_name='B', size_x=0.3, size_y=0.4, local_x=0.3)
    c1 = SimpleNamespace(reference='C1', footprint_name='Capacitor_SMD:C_0402', layer='F.Cu',
                         x=13.7, y=10.0, rotation=0.0, pads=[p1, p2])
    segs = [make_seg(13.4, 10.0, 16.0, 12.0, net_id=1, width=0.15)] if track else []
    bi = BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 20.0, 20.0))
    vias = [make_via(13.4, 10.0, net_id=1, size=0.3, drill=0.15)] if via else []
    return make_pcb(board_info=bi, footprints={'U1': u1, 'C1': c1}, segments=segs, vias=vias, zones=[])


class TestTheStepDoesNotMoveIt(unittest.TestCase):
    def test_off_the_movers_once_a_track_dead_ends_on_it(self):
        self.assertEqual(movable_cap_refs(_cap_by_array(False), None), {'C1'})
        self.assertEqual(movable_cap_refs(_cap_by_array(True), None), set())

    def test_a_mover_again_when_that_track_ends_at_a_via_in_the_pad(self):
        self.assertEqual(movable_cap_refs(_cap_by_array(True, via=True), None), {'C1'})


if __name__ == '__main__':
    unittest.main()
