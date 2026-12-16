#!/usr/bin/env python3
"""A pad over a pour another group of its net owns is one via from that group
(py_router/single_ended_routing.py: _pour_anchors; connectivity.py:
compute_component_mst_edges' `near`).

  python3 tests/test_mst_pour_anchors.py

The multipoint MST measured groups terminal to terminal only, so a pad over its
net's pour, owned by another group, was joined to the next pad along the
surface: the pads of an LED row over their rail's plane became one thin chain
9.5 mm a link, and the in-run plane tap never saw them, since a chained pad is
connected. Anchored, each joins the pour's group.

1. compute_component_mst_edges: two pads over a third group's pour, 10 mm from
   it and 1 mm apart, join that group (at its terminal nearest them), not each
   other; with no `near` the MST is the surface one, as before; an anchor
   further than a surface edge does not replace it.
2. _pour_anchors on a stub pour of two fill regions: a pad off the pour's
   layer over a region another group covers is anchored to that group; one over
   its own group's region, one over a region no group covers, one off the fill
   and the pads on the pour's layer are not; a via span narrower than the
   stack, a probe route, and a net with no pour anchor nothing.
"""
import os
import sys
from types import SimpleNamespace

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from connectivity import compute_component_mst_edges     # noqa: E402
import plane_fill_model                                   # noqa: E402
import single_ended_routing as SER                         # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def joins(edges):
    return {frozenset((a, b)) for a, b, _d in edges}


def test_mst():
    print("1. compute_component_mst_edges with near")
    # group 0: terminals 0 and 1 (the pour's owner); terminals 2 and 3 over its
    # pour, 10 mm from terminal 1 and 1 mm apart
    pos = [(-5.0, 0.0), (0.0, 0.0), (10.0, 0.0), (11.0, 0.0)]
    comp = {0: 0, 1: 0, 2: 2, 3: 3}
    plain = compute_component_mst_edges(pos, comp)
    expect(joins(plain) == {frozenset((1, 2)), frozenset((2, 3))},
           f"no near: the surface MST, 1-2 then 2-3 ({plain})")
    near = {2: {0: 0.0}, 3: {0: 0.0}}
    got = compute_component_mst_edges(pos, comp, near=near)
    expect(joins(got) == {frozenset((1, 2)), frozenset((1, 3))},
           f"anchored: each pad joins the owner at its nearest terminal ({got})")
    expect(all(d == 0.0 for _a, _b, d in got), f"each at the anchor's distance ({got})")
    far = compute_component_mst_edges(pos, comp, near={2: {0: 0.0}, 3: {0: 50.0}})
    expect(joins(far) == {frozenset((1, 2)), frozenset((2, 3))},
           f"an anchor further than a surface edge leaves the surface edge ({far})")


class StubFill:
    """a pour of two regions: 1 for x < 5, 2 for 5 <= x < 15, none past"""
    ok = True
    labels = np.array([[0, 1, 2]])

    @staticmethod
    def query_component(x, y):
        return 1 if x < 5 else (2 if x < 15 else 0)


def _row(x, layer_idx, comp_layers):
    pad = SimpleNamespace(layers=comp_layers)
    return (0, 0, layer_idx, x, 0.0, pad)


def test_pour_anchors():
    print("2. _pour_anchors on a stub pour")
    L = ['F.Cu', 'B.Cu']
    pcb = SimpleNamespace(zones=[SimpleNamespace(net_id=1, layer='B.Cu')], vias=[],
                          segments=[], pads_by_net={},
                          board_info=SimpleNamespace(copper_layers=L))
    rows = [_row(1.0, 1, ['B.Cu']),     # 0: group 0's pad on the pour's layer: owns region 1
            _row(2.0, 0, ['F.Cu']),     # 1: group 1 over region 1 -> one via from group 0
            _row(3.0, 0, ['F.Cu']),     # 2: group 0 over its own region
            _row(8.0, 1, ['B.Cu']),     # 3: group 2's pad on the pour's layer: owns region 2
            _row(9.0, 0, ['F.Cu']),     # 4: group 1 over region 2 -> one via from group 2
            _row(20.0, 0, ['F.Cu'])]    # 5: off the fill
    comps = {0: 0, 1: 1, 2: 0, 3: 2, 4: 1, 5: 5}
    orig = plane_fill_model.get_zone_model
    plane_fill_model.get_zone_model = lambda pcb_data, z: StubFill()
    try:
        cfg = SimpleNamespace()
        got = SER._pour_anchors(pcb, 1, rows, comps, L, None, cfg, {}, {})
        expect(got == {1: {0: 0.0}, 4: {2: 0.0}},
               f"the pads off the pour's layer over another group's region, and only "
               f"those ({got})")
        bare = [_row(2.0, 0, ['F.Cu']), _row(9.0, 0, ['F.Cu'])]
        got = SER._pour_anchors(pcb, 1, bare, {0: 0, 1: 1}, L, None, cfg, {}, {})
        expect(got == {}, f"a region no group covers anchors nothing ({got})")
        expect(SER._pour_anchors(pcb, 1, rows, comps, L, None,
                                 SimpleNamespace(via_span=('F.Cu', 'In1.Cu')), {}, {}) == {},
               "a via span narrower than the stack anchors nothing")
        expect(SER._pour_anchors(pcb, 1, rows, comps, L, None,
                                 SimpleNamespace(plan_probe=True), {}, {}) == {},
               "a probe route anchors nothing")
        expect(SER._pour_anchors(pcb, 2, rows, comps, L, None, cfg, {}, {}) == {},
               "a net with no pour anchors nothing")
    finally:
        plane_fill_model.get_zone_model = orig


def main():
    test_mst()
    test_pour_anchors()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: test_mst_pour_anchors")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
