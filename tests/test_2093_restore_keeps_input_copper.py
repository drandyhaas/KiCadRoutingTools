#!/usr/bin/env python3
"""#2093: a restore puts a ripped net's copper back whole.

A rip saves the net's copper and a restore re-commits it through
`add_route_to_pcb_data(..., trace_event='restore')`. That commit used to run
the micro-segment weld and the per-commit dead-end prune meant for a FRESH
route. A pre-existing net that is only partly routed on the input has dead
ends by design, so the prune dropped them; the log still said "original
copper restored", and the #220 stale-input strip then (correctly, for what
the board held) took those input segments out of the written file too. The
run shipped the net with most of its input copper gone.

Checks, with no routing:

  1. a partly routed net (dead-end chain off one pad, a stub at the other,
     a sub-0.01 mm piece in the chain) is ripped and restored: every segment
     comes back, the same objects, geometry untouched, and the #220 strip
     finds nothing stale; committed as a fresh route ('route'), the prune
     and weld do act on the same copper -- so check 1 is not vacuous;
  2. on an in-repo board whose nets are partly routed, ripping and
     restoring each net in turn leaves every input segment on the board,
     and the #220 strip finds nothing stale.

    python3 tests/test_2093_restore_keeps_input_copper.py
"""
import contextlib
import io
import os
import sys

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from run_utils import evidence  # noqa: E402
from kicad_parser import Pad, PCBData, Segment, parse_kicad_pcb  # noqa: E402
from pcb_modification import (add_route_to_pcb_data,  # noqa: E402
                              remove_route_from_pcb_data)
from route import compute_stale_input_segments  # noqa: E402

BOARD = os.path.join(REPO, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb')
FAILS = []
NET = 1


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def seg(a, b, net=NET):
    return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                   width=0.2, layer='F.Cu', net_id=net)


def pad(xy, net=NET):
    return Pad(component_ref='U1', pad_number=f'{xy}', global_x=xy[0],
               global_y=xy[1], local_x=0.0, local_y=0.0, size_x=0.3,
               size_y=0.3, shape='rect', layers=['F.Cu'], net_id=net,
               net_name=f'n{net}')


def geom(s):
    return (s.layer, s.start_x, s.start_y, s.end_x, s.end_y, s.width)


def partly_routed():
    """Pad A at (0, 0), pad B at (10, 0). From A a chain runs toward B and
    stops in open space at (6, 1), with an 8 um piece inside it; at B a
    short stub. Neither piece reaches the other pad."""
    return [seg((0, 0), (2, 0)),
            seg((2, 0), (2.008, 0)),          # sub-0.01 mm piece
            seg((2.008, 0), (5, 0)),
            seg((5, 0), (6, 1)),
            seg((10, 0), (9, 0))]


def board(segs):
    return PCBData(board_info=None, nets={}, footprints={}, vias=[],
                   segments=list(segs),
                   pads_by_net={NET: [pad((0, 0)), pad((10, 0))]})


def check_synthetic():
    print("1. a partly routed net, ripped and restored")
    segs = partly_routed()
    before = [geom(s) for s in segs]
    pcb = board(segs)
    saved = {'new_segments': list(segs), 'new_vias': []}
    remove_route_from_pcb_data(pcb, saved)
    ok(not pcb.segments, "the rip takes the net's copper off the board")
    with contextlib.redirect_stdout(io.StringIO()):
        add_route_to_pcb_data(pcb, saved, trace_event='restore')
    ok(len(pcb.segments) == len(segs)
       and all(any(b is s for b in pcb.segments) for s in segs),
       f"the restore puts all {len(segs)} segments back, the same objects "
       f"(got {len(pcb.segments)})")
    ok([geom(s) for s in segs] == before,
       "no restored segment's geometry changed")
    ok(len(saved['new_segments']) == len(segs),
       "the saved result still carries every segment")
    stale = compute_stale_input_segments({NET: segs}, {NET}, pcb.segments, [])
    ok(not stale, f"the #220 strip finds nothing stale (found {len(stale)})")

    # The same copper as a fresh route: weld and prune act on it.
    fresh = partly_routed()
    pcb2 = board([])
    res = {'new_segments': list(fresh), 'new_vias': []}
    with contextlib.redirect_stdout(io.StringIO()):
        add_route_to_pcb_data(pcb2, res)
    ok(len(pcb2.segments) < len(fresh),
       f"committed as a fresh route, the prune and weld drop pieces "
       f"({len(fresh)} -> {len(pcb2.segments)}), so check 1 tests them")


def check_board():
    print("2. every net of a partly routed in-repo board, ripped and restored")
    evidence(BOARD)
    with contextlib.redirect_stdout(io.StringIO()), \
            contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(BOARD)
    orig = {}
    for s in pcb.segments:
        orig.setdefault(s.net_id, []).append(s)
    orig_geom = {id(s): geom(s) for s in pcb.segments}
    nets = sorted(n for n in orig if n)
    for nid in nets:
        saved = {'new_segments': list(orig[nid]),
                 'new_vias': [v for v in pcb.vias if v.net_id == nid]}
        remove_route_from_pcb_data(pcb, saved)
        with contextlib.redirect_stdout(io.StringIO()):
            add_route_to_pcb_data(pcb, saved, trace_event='restore')
    on_board = {id(s) for s in pcb.segments}
    lost = {pcb.nets[n].name: sum(id(s) not in on_board for s in orig[n])
            for n in nets}
    lost = {k: v for k, v in lost.items() if v}
    ok(not lost, f"{len(nets)} nets ripped and restored, no input segment "
       f"lost (lost: {dict(list(lost.items())[:6])}"
       f"{' ...' if len(lost) > 6 else ''})")
    moved = sum(geom(s) != orig_geom[id(s)] for s in pcb.segments
                if id(s) in orig_geom)
    ok(moved == 0, f"no restored segment moved (moved: {moved})")
    stale = compute_stale_input_segments(orig, set(nets), pcb.segments, [])
    ok(not stale, f"the #220 strip finds nothing stale (found {len(stale)})")


def main():
    check_synthetic()
    check_board()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: #2093 a restore puts a ripped net's copper back whole")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
