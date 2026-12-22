#!/usr/bin/env python3
"""A rescue exchange asks a gap's whole box before the pockets round its two
ends, and keeps no exchange that takes the last via site a poured pad still
waits on.

  1. `_exchange_boxes`: a long gap -> [[box], pockets], each pocket
     RESCUE_EXCHANGE_WINDOW round one end; a gap the pockets cover -> [[box]].
  2. `_pending_taps_taken`, before/after: a pad off its pour that had a free
     tap-via site before the exchange and has none after is flagged; copper
     that takes one site of several, a pad that had none anyway, a pad on its
     pour, a moved net's pad and a through-hole pad are not.
  3. hostile rules: the site is the board's own via and clearance, so a board
     with a large via and clearance flags copper the small-rules board passes.
  4. wiring: a window that lifts the same pieces as an earlier one of the gap
     is not asked again; a guard that refuses the exchange leaves the board as
     it was.

    python3 tests/test_rescue_exchange_pockets.py
"""
import os
import sys
from types import SimpleNamespace as NS

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import net_rescue  # noqa: E402
import protected_nets  # noqa: E402
import rip_restore  # noqa: E402
import routing_defaults as defaults  # noqa: E402
import pair_exchange  # noqa: E402
pair_exchange.opt_in_reset('board')  # these rows run the opt-in (board) path, #2244


def pad(x, y, s=0.4, drill=0.0):
    return NS(global_x=x, global_y=y, size_x=s, size_y=s, drill=drill)


def seg(x0, y0, x1, y1, net=3, w=0.1):
    return NS(start_x=x0, start_y=y0, end_x=x1, end_y=y1, width=w, net_id=net)


def walls(d):
    """another net's tracks left, right and below the pad at (5, 0), `d` off it"""
    return [seg(5 - d, -3, 5 - d, 3), seg(5 + d, -3, 5 + d, 3), seg(2, -d, 8, -d)]


def board(pads_gnd, on_pour, segs):
    """Net 2 (poured) has pads; `on_pour` of them sit on its main component."""
    pcb = NS(zones=[NS(net_id=2), NS(net_id=1)], pads_by_net={2: pads_gnd},
             segments=list(segs), vias=[])
    comp = {0: [p for p in pads_gnd if p in on_pour] or [NS()],
            -1: [p for p in pads_gnd if p not in on_pour]}
    return pcb, comp


def taken(pcb, comp, cfg, new_s, moved=()):
    before = (list(pcb.segments), list(pcb.vias))
    pcb.segments = before[0] + list(new_s)
    real = net_rescue._net_component_info
    net_rescue._net_component_info = lambda _pcb, _n: (len(comp), {}, comp)
    try:
        return net_rescue._pending_taps_taken(pcb, cfg, 1, list(moved), new_s, [], before)
    finally:
        net_rescue._net_component_info = real
        pcb.segments = before[0]


def main():
    m = defaults.RESCUE_EXCHANGE_WINDOW
    print('1. the windows')
    long_gap = (0, 0.0, 0.0, 20.0, 0.0)
    w = net_rescue._exchange_boxes(long_gap)
    assert len(w) == 2 and len(w[0]) == 1 and len(w[1]) == 2, w
    assert w[0][0] == (-m, -m, 20 + m, m), ('the box first', w)
    assert w[1][0] == (-m, -m, m, m) and w[1][1] == (20 - m, -m, 20 + m, m), w
    short = (0, 0.0, 0.0, m, 0.0)
    assert net_rescue._exchange_boxes(short) == [[(-m, -m, 2 * m, m)]], 'pockets cover it: box only'
    print('   PASS')

    print('2. the last tap site, before/after')
    cfg = NS(via_size=0.45, clearance=0.15)
    top = [seg(4.0, 0.5, 6.0, 0.5, net=1)]
    off = pad(5.0, 0.0)
    pcb, comp = board([off], [], walls(0.7))
    assert taken(pcb, comp, cfg, top) == [off], 'the only free site taken'
    pcb_open, comp_open = board([off], [], [])
    assert taken(pcb_open, comp_open, cfg, top) == [], 'one site of several'
    pcb_shut, comp_shut = board([off], [], walls(0.7) + [seg(2, 0.7, 8, 0.7)])
    assert taken(pcb_shut, comp_shut, cfg, top) == [], 'no site before either'
    on = pad(5.0, 0.0)
    pcb_on, comp_on = board([on], [on], walls(0.7))
    assert taken(pcb_on, comp_on, cfg, top) == [], 'on its pour already'
    assert taken(pcb, comp, cfg, top, moved=[2]) == [], 'a moved net is rejoined'
    th = pad(5.0, 0.0, drill=0.3)
    pcb_th, comp_th = board([th], [], walls(0.7))
    assert taken(pcb_th, comp_th, cfg, top) == [], 'a through-hole pad waits on no tap'
    print('   PASS')

    print('3. hostile rules: the board\'s own via and clearance')
    far = [seg(4.0, 1.2, 6.0, 1.2, net=1)]
    pcb_w, comp_w = board([off], [], walls(1.0))
    assert taken(pcb_w, comp_w, cfg, far) == []
    big = NS(via_size=0.8, clearance=0.3)
    assert taken(pcb_w, comp_w, big, far) == [off], 'a larger via and clearance need a larger site'
    print('   PASS')

    print('4. wiring: one ask per lift set; a refused exchange restores the board')
    mine = seg(0.0, 0.2, 4.0, 0.2, net=5)
    other = seg(0.0, -3.0, 0.0, 3.0, net=7)
    pcb = NS(segments=[mine, other], vias=[], nets={1: NS(name='A'), 5: NS(name='B')}, zones=[])
    state = NS(pcb_data=pcb, config=NS(via_size=0.45, clearance=0.15),
               routed_results={5: {'new_segments': [mine], 'new_vias': []}})
    gap = (0, 0.0, 0.0, 4.0, 0.0)
    calls = []
    way = seg(0.0, 0.0, 4.0, 0.0, net=1)
    saved = (protected_nets.exchange_refusal, rip_restore._conflict_sweep, net_rescue._attempt_edge,
             net_rescue._net_component_info, net_rescue._rejoin_parts, net_rescue._pending_taps_taken)
    try:
        protected_nets.exchange_refusal = lambda _p, _n: None
        rip_restore._conflict_sweep = lambda *_a, **_k: {5}
        net_rescue._attempt_edge = lambda *_a, **_k: (calls.append(1), (None, None))[1]
        asked = []
        boxes = [[(-1, -1, 5, 1)], [(-1, -1, 1, 1), (3, -1, 5, 1)]]
        for b in boxes:
            assert net_rescue._exchange_gap(state, 1, gap, None, {}, boxes=b, asked=asked) is None
        assert len(calls) == 1, ('the pockets lift what the box did: not asked again', calls)

        net_rescue._attempt_edge = lambda *_a, **_k: ({'new_segments': [way], 'new_vias': []}, NS())
        # (the net joins once its way is laid; the moved net stays one part)
        net_rescue._net_component_info = lambda _p, n: (
            (1 if any(o is way for o in pcb.segments) else 2) if n == 1 else 1, {}, {})
        net_rescue._rejoin_parts = lambda *_a, **_k: 1
        net_rescue._pending_taps_taken = lambda *_a, **_k: [pad(9, 9)]
        before = list(pcb.segments)
        assert net_rescue._exchange_gap(state, 1, gap, None, {}, boxes=boxes[0]) is None
        assert pcb.segments == before and pcb.vias == [], 'the guard refused: the board as it was'

        def boom(*_a, **_k):
            raise RuntimeError('guard')
        net_rescue._pending_taps_taken = boom
        try:
            net_rescue._exchange_gap(state, 1, gap, None, {}, boxes=boxes[0])
            raise AssertionError('expected the error')
        except RuntimeError:
            pass
        assert pcb.segments == before and pcb.vias == [], 'an error in a keep check: the board as it was'
    finally:
        (protected_nets.exchange_refusal, rip_restore._conflict_sweep, net_rescue._attempt_edge,
         net_rescue._net_component_info, net_rescue._rejoin_parts, net_rescue._pending_taps_taken) = saved
    print('   PASS')
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
