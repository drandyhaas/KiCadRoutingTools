#!/usr/bin/env python3
"""With ONE usable routing layer the net rescue does not search its via
step-down rungs again: each would search exactly the graph the rung before it
searched.

A step-down rung differs from the rung before it only in via geometry
(`net_rescue._VIA_GEOMETRY`), which reaches a search only as via legality.
With one usable layer -- one copper layer, or `--layers` naming one, which
leaves the others forbidden -- no via can change a state when every seed on
a forbidden layer has a twin on the usable one (`_repeats_search` states the
conditions). A rescue on one layer searched every failed floor rung once per
via rung all the same: on a `--layers F.Cu` route of
kicad_files/flat_hierarchy.kicad_pcb at fat geometry, 126 of 126 such
searches came back with the iteration count of the rung before them, a third
of the rescue's search time. `_attempt_edge` now skips a rung that
`_repeats_search` says repeats the last one it searched.

Fixture: kicad_files/flat_hierarchy.kicad_pcb, its two-pad net of
through-hole pads with the shortest gap, one pad walled in by a closed ring of
another net's track, so every rung's search fails. Each arm is
`_attempt_edge` on the gap, as shipped and with `_repeats_search` answering
no (every rung searched). (Both without the answer the last rung gives for all
when its search runs out of ground, `_ran_out`: tests/test_rescue_last_rung_first.py):
  1. one layer: the same answer (no route); of the via rungs only the last is
     searched, before all others (6 searches, not 7); and in the
     every-rung arm each via rung's search spent exactly the iterations of the
     rung before them -- the search the shipped arm leaves out is that rung's
     again;
  2. two layers, the second forbidden (what `--layers` naming one builds;
     the through-hole pads seed both): the same;
  3. two usable layers (the ring on both, the control): nothing is skipped --
     vias reach the other layer there, so each via rung is a different
     search.

    python3 tests/test_rescue_one_layer_via_rungs.py
"""
import contextlib
import io
import math
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import net_rescue                                                # noqa: E402
import single_ended_routing                                      # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment               # noqa: E402
from routing_config import GridRouteConfig                       # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
RING_HALF = 1.6        # mm from the walled pad's centre to the ring's centreline
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def _net(pcb):
    """(net id, the pad walled in, the other pad): the two-pad net of
    through-hole pads with the shortest gap."""
    rows = []
    for nid in sorted(pcb.nets):
        pads = pcb.pads_by_net.get(nid, [])
        if nid and len(pads) == 2 and all((p.drill or 0) > 0 for p in pads):
            a, b = pads
            rows.append((math.hypot(a.global_x - b.global_x, a.global_y - b.global_y),
                         nid, a, b))
    _d, nid, a, b = min(rows, key=lambda r: (r[0], r[1]))
    return nid, a, b


def attempt(layers, every_rung, layer_costs=None):
    """`_attempt_edge` on the net's gap -> (result, [(via size, iterations)]
    per search)."""
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(BOARD)
    nid, a, b = _net(pcb)
    wall_net = next(n for n in pcb.nets if n not in (0, nid))
    h = RING_HALF
    corners = [(a.global_x - h, a.global_y - h), (a.global_x + h, a.global_y - h),
               (a.global_x + h, a.global_y + h), (a.global_x - h, a.global_y + h)]
    for layer in layers:
        for (x0, y0), (x1, y1) in zip(corners, corners[1:] + corners[:1]):
            pcb.segments.append(Segment(start_x=x0, start_y=y0, end_x=x1, end_y=y1,
                                        width=0.2, layer=layer, net_id=wall_net))
    pcb._copper_epoch = getattr(pcb, '_copper_epoch', 0) + 1
    cfg = GridRouteConfig(layers=list(layers), track_width=0.8, clearance=0.7,
                          via_size=1.0, via_drill=0.6, grid_step=0.1,
                          layer_costs=list(layer_costs or []))
    gap = (math.hypot(b.global_x - a.global_x, b.global_y - a.global_y),
           a.global_x, a.global_y, b.global_x, b.global_y)
    searches = []
    real_search = single_ended_routing.route_net_with_obstacles
    real_repeats = getattr(net_rescue, '_repeats_search', None)

    def counted(board, net_id, c, *args, **kw):
        # (the whole search of each, not whether the map has any way: path_only)
        r = real_search(board, net_id, replace(c, path_only=False), *args, **kw)
        searches.append((round(c.via_size, 4), int((r or {}).get('iterations') or 0)))
        return r
    single_ended_routing.route_net_with_obstacles = counted
    real_ran_out, net_rescue._ran_out = net_rescue._ran_out, lambda *a: False
    if every_rung:
        net_rescue._repeats_search = lambda *a: False
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            result, used = net_rescue._attempt_edge(
                pcb, nid, gap, cfg, None,
                island_points={(round(a.global_x, 3), round(a.global_y, 3))})
    finally:
        single_ended_routing.route_net_with_obstacles = real_search
        net_rescue._ran_out = real_ran_out
        if real_repeats is not None:
            net_rescue._repeats_search = real_repeats
        elif hasattr(net_rescue, '_repeats_search'):
            del net_rescue._repeats_search
    return result, searches


def main():
    print(f"a two-pad net, one pad walled in, on {os.path.basename(BOARD)}")
    print("1. one layer")
    got, s_got = attempt(['F.Cu'], every_rung=False)
    ref, s_ref = attempt(['F.Cu'], every_rung=True)
    check("no route either way (every rung fails)", got is None and ref is None)
    vias = [v for v, _ in s_ref]
    run = max(vias)
    n_via_rungs = sum(1 for v in vias if v != run)
    check("the ladder has via step-down rungs", n_via_rungs >= 1,
          f"via sizes searched: {vias}")
    # (the last rung is asked first)
    check("of the via rungs the last alone is searched", vias[0] == min(vias) and len(s_got) == len(s_ref) - n_via_rungs + 1,
          f"{len(s_got)} searches vs {len(s_ref)} with every rung")
    floor = [n for v, n in s_ref if v == run][-1]
    check("each via rung, searched, repeats the rung before them iteration for iteration",
          all(n == floor for v, n in s_ref if v != run), f"{s_ref}")
    check("the searches it does run are the every-rung arm's own",
          s_got == [s for i, s in enumerate(s_ref) if s[0] == run or i == 0], f"{s_got}")
    print("2. two layers, the second forbidden")
    got3, s_got3 = attempt(['F.Cu', 'B.Cu'], every_rung=False, layer_costs=[1.0, -1])
    ref3, s_ref3 = attempt(['F.Cu', 'B.Cu'], every_rung=True, layer_costs=[1.0, -1])
    vias3 = [v for v, _ in s_ref3]
    n3 = sum(1 for v in vias3 if v != max(vias3))
    check("no route either way", got3 is None and ref3 is None)
    check("of the via rungs the last alone is searched", n3 >= 1 and len(s_got3) == len(s_ref3) - n3 + 1,
          f"{len(s_got3)} searches vs {len(s_ref3)} with every rung")
    floor3 = [n for v, n in s_ref3 if v == max(vias3)][-1]
    check("each via rung, searched, repeats the rung before them",
          all(n == floor3 for v, n in s_ref3 if v != max(vias3)), f"{s_ref3}")
    print("3. two usable layers (the control)")
    got2, s_got2 = attempt(['F.Cu', 'B.Cu'], every_rung=False)
    ref2, s_ref2 = attempt(['F.Cu', 'B.Cu'], every_rung=True)
    check("no route either way", got2 is None and ref2 is None)
    check("every rung searched, via rungs included", s_got2 == s_ref2
          and len({v for v, _ in s_got2}) > 1, f"{len(s_got2)} vs {len(s_ref2)} searches")
    print()
    if failures:
        print(f"FAILED: {len(failures)} check(s): " + '; '.join(failures))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
