#!/usr/bin/env python3
"""The last-resort via in a pad at the board's edge keeps the edge clearance where it can.

A pad whose own copper stands nearer to the edge than the clearance let the
last-resort via (#189) stand as near to it as the pad does (#448). A connector's
pad 1.3 mm long, its end 0.10 mm from the edge, got its via at that end, 0.12 mm
from the edge where 0.2 is asked, though the pad's other end was free. Now the
via is asked for at the full clearance first, in the pad and then beside it, and
as near as the pad only where neither has room.

Board: a pad across the edge band, a track of another net under its middle on
the other layer. The free sites in the pad, for the smallest via alone: near the
edge, and at the far end, further from the pad's middle.

    python3 -X utf8 tests/test_unblock_via_edge_clearance.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import env_knobs  # noqa: E402
import single_ended_routing as ser  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402

EDGE, FAILS = 0.2, []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def via(length):
    """(the via's place, its size, its stub) for a pad LENGTH mm long, 0.10 mm from the edge at y = 0"""
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(f'''(kicad_pcb (version 20240108) (generator test)
 (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (44 "Edge.Cuts" user))
 (net 0 "") (net 1 "A") (net 2 "B")
 (gr_line (start 0 0) (end 20 0) (layer "Edge.Cuts") (width 0.1))
 (gr_line (start 20 0) (end 20 18) (layer "Edge.Cuts") (width 0.1))
 (gr_line (start 20 18) (end 18 20) (layer "Edge.Cuts") (width 0.1))
 (gr_line (start 18 20) (end 0 20) (layer "Edge.Cuts") (width 0.1))
 (gr_line (start 0 20) (end 0 0) (layer "Edge.Cuts") (width 0.1))
 (footprint "t:c" (layer "F.Cu") (at 10 {0.1 + length / 2})
  (property "Reference" "J1" (at 0 0) (layer "F.SilkS"))
  (pad "1" smd rect (at 0 0) (size 0.3 {length}) (layers "F.Cu" "F.Mask") (net 1 "A")))
 (segment (start 1 0.83) (end 19 0.83) (width 0.54) (layer "B.Cu") (net 2))
)
''')
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.05, clearance=0.127, track_width=0.127, via_size=0.45,
                              via_drill=0.3, board_edge_clearance=EDGE, hole_to_hole_clearance=0.25)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            got = ser._place_shrunk_via_in_pad_impl(pcb.footprints['J1'].pads[0], None, cfg, pcb, 1, GridCoord(cfg.grid_step), cfg.layers)
    return got and (got[0].x, got[0].y, got[0].size, got[3])


def main():
    x, y, size, stub = via(1.3)
    # Mutation: the pad's own distance asked for at once -- y 0.25, 0.100 mm from the edge.
    check('the via stands in the pad, at its far end', not stub and abs(x - 10) < 0.16 and 1.0 < y < 1.41, (x, y))
    check('...and keeps the edge clearance', y - size / 2 >= EDGE - 1e-6, f'{y - size / 2:.3f} mm')
    got = via(0.9)
    check('with no room there it stands beside the pad, at the clearance', got and got[3] and got[1] - got[2] / 2 >= EDGE - 1e-6, got and got[:3])
    radius, env_knobs.ESCAPE_STUB_RADIUS = env_knobs.ESCAPE_STUB_RADIUS, 0.0
    try:
        got = via(0.9)
    finally:
        env_knobs.ESCAPE_STUB_RADIUS = radius
    check('with none beside it either, in the pad and no nearer to the edge than the pad', got and not got[3]
          and 0.1 - 1e-6 <= got[1] - got[2] / 2 < EDGE, got and got[:3])
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
