#!/usr/bin/env python3
"""Where a track ends is read alike by the checks that report a soft joint and
by the pass that bridges it.

1. Two ends no more than SOFT_JOINT_MIN_GAP (0.010 mm) apart are one point. The
   checks keyed ends by their position rounded to 1 um, so a track and a route
   that meet 0.8 um apart (82.2 and 82.199167, fsae_custom_bms SPI_RDY) could
   round to two points. A spur of the route from there, 0.071 mm long, was then
   reported as a gap between its loose end and the track it is joined to.
2. A track laid twice on one span has one free end, not a shared vertex. The
   checks counted it so (#1550); close_soft_joints counted each copy, and left
   the joint they report.

    python3 tests/test_soft_joint_ends_agree.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))
sys.path.insert(0, TESTS_DIR)

from test_1550_stacked_copy_soft_joint import _board     # noqa: E402
from check_drc import run_drc                            # noqa: E402
from check_weird import _check_soft_joints               # noqa: E402
from kicad_parser import parse_kicad_pcb                 # noqa: E402
from pcb_modification import close_soft_joints           # noqa: E402
from routing_config import GridRouteConfig               # noqa: E402

FAILS = []
W = 0.15
PADS = [('U1', 2.0, 5.0, 0.4, 0.4, 'A'), ('R1', 12.0, 5.05, 0.4, 0.4, 'A')]


def check(label, got, want):
    ok = got == want
    print(f"  [{'ok' if ok else 'FAIL'}] {label}: got {got!r}, want {want!r}")
    if not ok:
        FAILS.append(label)


def look(segs, bridge=False):
    """(check_drc's soft joints, check_weird's, bridges laid), the checks run
    after the bridging where `bridge`"""
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
        path = os.path.join(td, 'b.kicad_pcb')
        _board(path, [(*s, W, 'A') for s in segs], PADS)
        laid = 0
        if bridge:
            pcb, added = parse_kicad_pcb(path), []
            cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.05,
                                  clearance=0.1, track_width=W)
            laid = close_soft_joints(added, pcb, None, cfg)
            more = [(s.start_x, s.start_y, s.end_x, s.end_y)
                    for r in added for s in r['new_segments']]
            _board(path, [(*s, W, 'A') for s in list(segs) + more], PADS)
        pcb = parse_kicad_pcb(path)
        drc = [v for v in run_drc(path, clearance=0.1, quiet=True, print_summary=False)
               if v['type'] == 'segment-endpoint-gap']
        weird = []
        nid = next(n.net_id for n in pcb.nets.values() if n.name == 'A')
        _check_soft_joints(nid, 'A', pcb.segments, pcb.vias, pcb.pads_by_net[nid],
                           weird, pcb.board_info.copper_layers)
    return len(drc), len(weird), laid


def main():
    lane, route = (2.0, 5.0, 7.0, 5.0), (7.05, 5.05, 12.0, 5.05)

    print('1. a lane and a route that meet, and a spur of the route from there')

    def met(x):
        """The route and its spur start at (x, 5), the lane ends at (7, 5)."""
        return look([lane, (x, 5.0, 12.0, 5.05), (x, 5.0, 7.05, 5.05)])[:2]
    check('at one point: none', met(7.0), (0, 0))
    check('0.8 um apart, 7.0 and 6.999167: none', met(6.999167), (0, 0))
    check('9 um apart: none', met(6.991), (0, 0))
    check('25 um apart: reported', min(met(6.975)) > 0, True)
    check('a lane and a route that do not meet: reported', look([lane, route])[:2], (1, 1))

    print('2. a lane that is laid twice')
    twice = [lane, (7.0, 5.0, 2.0, 5.0)]
    check('reported', look(twice + [route])[:2], (1, 1))
    check('bridged once, then none', look(twice + [route], bridge=True), (0, 0, 1))
    check('laid once: as before', look([lane, route], bridge=True), (0, 0, 1))

    if FAILS:
        print(f'\nFAILED ({len(FAILS)}): {FAILS}')
        sys.exit(1)
    print('\nPASS')


if __name__ == '__main__':
    main()
