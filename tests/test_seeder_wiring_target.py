#!/usr/bin/env python3
"""Where a part adds the least wire (`grid_router.Placement.wants`, the anneal's
jump): each net is priced by its spanning tree, not by its connections one by
one.

A part joining a net lengthens the net's pad tree by its distance to the
nearest placed pad (Prim's step). So each NET is one vote, however many parts
it reaches:
  1. a net on six parts no longer outvotes a two-pin net 5:1 (voting once per
     (partner, net) pulled the part into the middle of the big net, where no
     partner is);
  2. duplicated pins (a USB-C receptacle's A6/B6) are two points of one tree,
     not two votes -- the run-7 bug, where they pulled the 27R pair 2:1 toward
     the connector, stays fixed;
  3. three nets meeting at one point put the part AT that point (the
     geometric median), where averaging stopped short of it;
  4. the vote goes to a PAD, never to the middle of another net's airwire,
     which the polish's pad tree would not credit;
  5. a net on very many parts draws no part: without another, the board's
     centre.
"""
import math

from placement_rig import part, placement

BOX = (-0.5, -0.5, 0.5, 0.5)


def wants(own, others, nets):
    """Where the first part wants to be: its pads `own` [(x, y, net)], the
    others' pads [[(x, y, net)], ..] where they are on the board."""
    parts = [part(BOX, pads) for pads in [own] + others]
    return placement(parts, [(0.0, 0.0, 0.0)] * len(parts), nets=nets).wants(0)


def test_a_big_net_is_one_vote():
    # net 0 to a part at x=0, net 1 to five parts in a row at x=20, y=0..20.
    # Voting per (partner, net) put the part 5/6 of the way to the row
    # (x=16.7); the tree vote puts it midway.
    x, y = wants([(0.0, 0.0, 0), (1.0, 0.0, 1)],
                 [[(0.0, 10.0, 0)]] + [[(20.0, 5.0 * i, 1)] for i in range(5)], 2)
    assert 0.0 <= x <= 20.0 and abs(x - 10.0) < 0.5, (
        f"expected x near 10 (one vote per net), got {x:.3f} -- the big net "
        f"outvotes the two-pin net again")
    assert abs(y - 10.0) < 0.5, y
    print(f"  PASS: a six-part net and a two-pin net pull equally ({x:.2f}, {y:.2f})")


def test_duplicated_pads_cast_no_extra_vote():
    # net 0 to a connector (TWO pads, A6+B6 at x=0) and net 1 to a chip (x=10).
    # The target is midway between the connector's nearer pad and the chip,
    # wherever its second pad is.
    def target(pads):
        return wants([(5.0, 5.0, 0), (6.0, 5.0, 1)], [pads, [(10.0, 5.0, 1)]], 2)
    one = target([(0.0, 5.0, 0)])
    two = target([(0.0, 5.0, 0), (0.0, 5.6, 0)])
    assert math.dist(one, two) < 0.35, (one, two)
    assert abs(one[0] - 5.0) < 1e-6, one
    print(f"  PASS: the doubled pad moves the target {math.dist(one, two):.2f} mm")


def test_three_nets_meeting_put_the_part_there():
    # Two nets reach (0, 0), one reaches (12, 0): the least wire puts the
    # part at (0, 0) (2 x 0 + 12), where the mean (4, 0) costs 4+4+8 = 16.
    x, y = wants([(0, 0, 0), (0, 0, 1), (0, 0, 2)],
                 [[(0.0, 0.0, 0), (0.0, 0.0, 1)], [(12.0, 0.0, 2)]], 3)
    assert math.hypot(x, y) < 0.05, (x, y)
    print("  PASS: two nets at one point outweigh the third")


def test_the_vote_is_a_pad_not_an_airwire():
    # net 0 runs between (0, 0) and (20, 0); net 1 goes to (10, 6). The
    # middle of net 0's airwire is 6 mm from there, but joining there is not a
    # pad-tree join: the target lies at a pad of net 0, not at (10, 0..6).
    x, y = wants([(0, 0, 0), (1, 0, 1)], [[(0.0, 0.0, 0)], [(20.0, 0.0, 0)], [(10.0, 6.0, 1)]], 2)
    near_a = math.dist((x, y), (0.0, 0.0)) + math.dist((x, y), (10.0, 6.0))
    assert abs(near_a - math.dist((0.0, 0.0), (10.0, 6.0))) < 0.05 or \
        abs(math.dist((x, y), (20.0, 0.0)) + math.dist((x, y), (10.0, 6.0))
            - math.dist((20.0, 0.0), (10.0, 6.0))) < 0.05, (x, y)
    print(f"  PASS: the target ({x:.2f}, {y:.2f}) lies between a pad of net 0 and the other net's")


def test_a_net_on_very_many_parts_draws_none():
    got = wants([(0.0, 0.0, 0)], [[(5.0, 0.0, 0)]], [(1.0, True, False, False)])
    assert got == (20.0, 20.0), got     # the board's centre
    print("  PASS: a net on very many parts draws no part to it")


if __name__ == '__main__':
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for fn in fns:
        print(f"--- {fn.__name__}")
        fn()
    print("ALL PASS")
