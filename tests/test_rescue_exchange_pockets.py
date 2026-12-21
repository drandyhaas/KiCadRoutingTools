#!/usr/bin/env python3
"""A rescue exchange asks the pockets round a gap's two ends before its whole
box, and keeps no exchange that takes the via site a poured pad still waits on.

  1. `_exchange_boxes`: a long gap -> [pockets, [box]], each pocket
     RESCUE_EXCHANGE_WINDOW round one end; a gap the pockets cover -> [[box]].
  2. `_pending_taps_taken`: new copper inside the ring a tap via beside a pad
     off its pour needs (half the pad, the board's via, its clearance) is
     flagged; outside it, or a pad already on its pour, or the net's own pour,
     is not.
  3. hostile rules: the ring is the board's own via and clearance, so a board
     with a large via and clearance flags copper the small-rules board passes.

    python3 tests/test_rescue_exchange_pockets.py
"""
import os
import sys
from types import SimpleNamespace as NS

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import net_rescue  # noqa: E402
import routing_defaults as defaults  # noqa: E402


def pad(x, y, s=0.4):
    return NS(global_x=x, global_y=y, size_x=s, size_y=s)


def seg(x0, y0, x1, y1, w=0.1):
    return NS(start_x=x0, start_y=y0, end_x=x1, end_y=y1, width=w)


def board(pads_gnd, on_pour):
    """Net 2 (poured) has pads; `on_pour` of them sit on its main component."""
    pcb = NS(zones=[NS(net_id=2), NS(net_id=1)], pads_by_net={2: pads_gnd})
    comp = {0: [p for p in pads_gnd if p in on_pour] or [NS()],
            -1: [p for p in pads_gnd if p not in on_pour]}
    return pcb, comp


def taken(pcb, comp, cfg, new_s, moved=()):
    real = net_rescue._net_component_info
    net_rescue._net_component_info = lambda _pcb, _n: (len(comp), {}, comp)
    try:
        return net_rescue._pending_taps_taken(pcb, cfg, 1, list(moved), new_s, [])
    finally:
        net_rescue._net_component_info = real


def main():
    m = defaults.RESCUE_EXCHANGE_WINDOW
    print('1. the windows')
    long_gap = (0, 0.0, 0.0, 20.0, 0.0)
    w = net_rescue._exchange_boxes(long_gap)
    assert len(w) == 2 and len(w[0]) == 2 and len(w[1]) == 1, w
    assert w[0][0] == (-m, -m, m, m) and w[0][1] == (20 - m, -m, 20 + m, m), w
    assert w[1][0] == (-m, -m, 20 + m, m), w
    short = (0, 0.0, 0.0, m, 0.0)
    assert net_rescue._exchange_boxes(short) == [[(-m, -m, 2 * m, m)]], 'pockets cover it: box only'
    print('   PASS')

    print('2. the tap ring')
    cfg = NS(via_size=0.45, clearance=0.15)
    off = pad(5.0, 0.0)
    pcb, comp = board([off], on_pour=[])
    ring = 0.2 + 0.45 + 0.15
    assert taken(pcb, comp, cfg, [seg(4.0, 0.5, 6.0, 0.5)]) == [off], 'across the ring'
    assert taken(pcb, comp, cfg, [seg(4.0, ring + 0.1, 6.0, ring + 0.1)]) == [], 'clear of it'
    on = pad(5.0, 0.0)
    pcb2, comp2 = board([on], on_pour=[on])
    assert taken(pcb2, comp2, cfg, [seg(4.0, 0.5, 6.0, 0.5)]) == [], 'on its pour already'
    assert taken(pcb, comp, cfg, [seg(4.0, 0.5, 6.0, 0.5)], moved=[2]) == [], 'a moved net is rejoined'
    print('   PASS')

    print('3. hostile rules: the board\'s own via and clearance')
    y = ring + 0.3
    near = [seg(4.0, y, 6.0, y)]
    assert taken(pcb, comp, cfg, near) == []
    big = NS(via_size=0.8, clearance=0.3)
    assert taken(pcb, comp, big, near) == [off], 'a larger via and clearance need a larger ring'
    print('   PASS')
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
