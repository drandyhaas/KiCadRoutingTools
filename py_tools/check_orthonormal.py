#!/usr/bin/env python3
"""The tracks that run at no multiple of 45 degrees and are longer than a grid step.

The router's moves, and every escape and join of this repo, run in the eight
directions. The one piece that need not is the last bit between the grid and
the middle of a pad that stands off it, and that is shorter than a grid step.
Anything longer was joined and not routed: it can cut across the ways of other
nets (#157 / #159), and no DRC names it, because KiCad allows any angle.
"""

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'instrument'}

import _path  # noqa: F401  (#522: makes ../py_router importable)

import argparse
import math

import routing_defaults
from geometry_utils import odd_angle_tracks
from kicad_parser import parse_kicad_pcb


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", help="Path to .kicad_pcb file")
    ap.add_argument("--grid-step", type=float, default=routing_defaults.GRID_STEP,
                    help="step of the grid the board was routed on, in mm: a track no longer "
                         f"than this is not reported (default: {routing_defaults.GRID_STEP:g})")
    ap.add_argument("--aside", type=float, default=0.005,
                    help="how far beside its direction a track's end may stand, in mm "
                         "(default: 0.005, what rounding leaves)")
    ap.add_argument("--baseline", metavar="BOARD",
                    help="the board the run was given: a track that lies in it as it is "
                         "its author's and is not reported")
    ap.add_argument("--max-list", type=int, default=40,
                    help="most tracks to list (default: 40)")
    args = ap.parse_args()

    pcb = parse_kicad_pcb(args.board)
    names = {nid: n.name for nid, n in pcb.nets.items()}
    found = odd_angle_tracks(pcb, args.grid_step, args.aside,
                             parse_kicad_pcb(args.baseline) if args.baseline else None)
    if not found:
        print(f"NO track longer than {args.grid_step:g} mm runs at any but a multiple of 45 degrees.")
        return 0
    print(f"FOUND {len(found)} track(s) longer than {args.grid_step:g} mm at no multiple of 45 degrees, "
          f"{sum(t[0] for t in found):.1f} mm in all:")
    for length, off, s in found[:args.max_list]:
        ang = math.degrees(math.atan2(s.end_y - s.start_y, s.end_x - s.start_x))
        print(f"  {names.get(s.net_id, '?')}  {length:.3f} mm at {ang:.1f} degrees "
              f"({off:.3f} mm aside)  {s.layer}  "
              f"({s.start_x:.3f},{s.start_y:.3f})->({s.end_x:.3f},{s.end_y:.3f})")
    if len(found) > args.max_list:
        print(f"  ... and {len(found) - args.max_list} more")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
