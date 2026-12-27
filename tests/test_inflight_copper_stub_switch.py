#!/usr/bin/env python3
"""The boxed-stub layer switch must see IN-FLIGHT copper (#310's class).

A phase-3 tap rip-up holds its new tap copper back while the ripped victims
re-route: it is in the working obstacle map and in the in-flight registry
(push_inflight_copper), not yet in pcb_data. The stub switch's checks walked
pcb_data only, so a victim's re-route moved its stub and drilled the pad via
through the pending track. hackrf-pro: SSP1_COPI's via at (105.65,137.05) on
SSP1_SCK's pending B.Cu tap, shipped as two shorting_items.

    python3 tests/test_inflight_copper_stub_switch.py
"""
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (_ROOT, os.path.join(_ROOT, 'py_router'), os.path.join(_ROOT, 'py_tools'),
           os.path.join(_ROOT, 'tests')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from design_rules import DesignRules, parse_dru  # noqa: E402
from kicad_parser import Segment, Via  # noqa: E402
from plane_pad_tap import push_inflight_copper, pop_inflight_copper  # noqa: E402
from layer_swap_optimization import _bare_pad_pair_vias_fit  # noqa: E402
from stub_layer_switching import (  # noqa: E402
    foreign_stub_registry, get_stub_info, stub_clear_of_foreign_tracks,
    switch_boxed_stub_near, validate_single_setback_clear,
    validate_single_stub_no_overlap, via_barrel_clear_of_foreign_copper)
from test_stub_swap_via_hole_to_hole import NET, _board, quiet  # noqa: E402

OTHER = 7
PX, PY = -25.7, -14.59          # the pad; its stub runs up to y = -12.59
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail else ''}")
    if not ok:
        failures.append(label)


def track(y, layer='B.Cu'):
    return Segment(start_x=PX - 2, start_y=y, end_x=PX + 2, end_y=y,
                   width=0.2, layer=layer, net_id=OTHER)


def switch(pcb, cfg):
    return quiet(switch_boxed_stub_near, pcb, NET, cfg, PX, -12.59)


def whole_switch():
    print("1. switch_boxed_stub_near")
    foreign_via = Via(x=PX, y=PY, size=0.45, drill=0.2,
                      layers=['F.Cu', 'B.Cu'], net_id=OTHER)
    for name, segs, vias in (("track", [track(PY)], []), ("via", [], [foreign_via])):
        pcb, cfg, _ = _board(via_offset=0)
        pcb.segments += segs
        pcb.vias += vias
        check(f"control: a committed foreign {name} at the pad refuses the switch",
              switch(pcb, cfg) is None)

        pcb, cfg, _ = _board(via_offset=0)
        token = push_inflight_copper(pcb, segs, vias)
        res = switch(pcb, cfg)
        check(f"the same {name} in flight refuses it, board unchanged",
              res is None and pcb.vias == []
              and all(s.layer == 'F.Cu' for s in pcb.segments),
              f"{len(pcb.vias)} via(s)")
        pop_inflight_copper(pcb, token)
        if res is None:
            check(f"control: once the {name}'s window closes the stub switches",
                  switch(pcb, cfg) is not None)


def each_reader():
    print("2. each check on its own, in flight against no window")
    pcb, cfg, _ = _board(via_offset=0)
    stub = get_stub_info(pcb, NET, PX, -12.59, 'F.Cu')
    new_via = Via(x=PX, y=PY, size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=NET)
    mid, tip = track(-13.6), track(-12.59 + cfg.track_width * 4)
    tip.width = 6.0             # covers every setback angle
    readers = (
        ("via barrel", track(PY),
         lambda: via_barrel_clear_of_foreign_copper(PX, PY, NET, pcb, cfg, set())[0]),
        ("pad via fit", track(PY),
         lambda: _bare_pad_pair_vias_fit(pcb, [new_via], cfg)[0]),
        ("moved stub vs tracks", mid,
         lambda: stub_clear_of_foreign_tracks(stub.segments, 'B.Cu', NET, pcb, cfg, set())[0]),
        ("stub overlap", mid,
         lambda: validate_single_stub_no_overlap(stub, 'B.Cu', {}, pcb)[0]),
        ("setback", tip,
         lambda: validate_single_setback_clear(stub, 'B.Cu', pcb, cfg)[0]),
        ("foreign stub registry", mid,
         lambda: not foreign_stub_registry(pcb, NET).get('B.Cu')),
    )
    for name, seg, clear in readers:
        before = clear()
        token = push_inflight_copper(pcb, [seg], [])
        during = clear()
        pop_inflight_copper(pcb, token)
        check(f"{name}: clear, blocked in flight, clear again",
              (before, during, clear()) == (True, False, True), (before, during))


def hostile_rules():
    print("3. hostile (coarse) rules: the board's own clearance decides, in flight too")
    y = PY - 0.55               # copper gap to the 0.45 pad via: 0.225 mm
    for clearance, fits in ((0.2, True), (0.5, False)):
        pcb, cfg, _ = _board(via_offset=0)
        cfg.clearance = clearance
        new_via = Via(x=PX, y=PY, size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=NET)
        token = push_inflight_copper(pcb, [track(y)], [])
        barrel = via_barrel_clear_of_foreign_copper(PX, PY, NET, pcb, cfg, set())[0]
        pair = _bare_pad_pair_vias_fit(pcb, [new_via], cfg)[0]
        switched = switch(pcb, cfg) is not None
        pop_inflight_copper(pcb, token)
        check(f"clearance {clearance}: 0.225 mm to the pending track "
              f"{'fits' if fits else 'is refused'}",
              (barrel, pair, switched) == (fits,) * 3, (barrel, pair, switched))


def hole_rule():
    print("4. a .kicad_dru hole_clearance rule (#1853) reads the pending copper too")
    # track edge to the pad via's 0.2 drill: 0.575 - 0.1 - 0.1 = 0.375 mm
    for least, fits in ((0.3, True), (0.5, False)):
        rules = DesignRules(copper_layers=['F.Cu', 'B.Cu'])
        rules.rules = parse_dru(f'(version 1)\n(rule "holes"\n  (constraint hole_clearance '
                                f'(min {least}mm)))\n')[0]
        for how in ("committed", "in flight"):
            pcb, cfg, _ = _board(via_offset=0)
            cfg.rules = rules
            new_via = Via(x=PX, y=PY, size=0.45, drill=0.2,
                          layers=['F.Cu', 'B.Cu'], net_id=NET)
            if how == "committed":
                pcb.segments.append(track(PY - 0.575))
            else:
                push_inflight_copper(pcb, [track(PY - 0.575)], [])
            pair = _bare_pad_pair_vias_fit(pcb, [new_via], cfg)[0]
            switched = switch(pcb, cfg) is not None
            check(f"rule {least}: 0.375 mm to the {how} track "
                  f"{'fits' if fits else 'is refused'}",
                  (pair, switched) == (fits,) * 2, (pair, switched))


if __name__ == '__main__':
    whole_switch()
    each_reader()
    hostile_rules()
    hole_rule()
    print(f"\n{len(failures)} failure(s)" if failures else "\nALL PASS")
    sys.exit(1 if failures else 0)
