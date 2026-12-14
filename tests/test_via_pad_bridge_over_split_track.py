#!/usr/bin/env python3
"""#2225: close_soft_joints' via->pad bridge (#470) is laid over a via->pad
track that the router wrote in pieces.

The bridge firms a via whose barrel edge sits within (-0.05, +track_width) of a
same-net SMD pad. It is skipped when the via is already served: a track on the
pad's layer from inside the via barrel to the pad. That test asked for ONE
segment doing it, but a plane weld's via->pad track comes out of the router as
a run of 0.05 mm grid steps, so no single segment qualifies and a second copy
of the track, a straight bridge from via centre to pad centre, is laid on top.
The collinear merge (#811), which runs after the bridge, then leaves the run
in its pieces under the bridge. On a 4-layer board (pulley, GND/+3V3 planes on
In1/In2, route.py --nets GND +3V3 after route_planes) 24 bridges of 0.77-1.76
mm were laid this way and 317 of the 512 segments ended up inside another
same-net segment; KiCad's DRC and connectivity are the same without them.

Geometry (pulley's GND via and C10.2, moved to the origin): via 0.6/0.3 at
(10, 10); 0.6 mm square pad centred 0.77 mm away, so the barrel edge is 0.17
mm from the pad copper (inside the 0.2 graze band at track width 0.2).

  1. the via->pad track in 0.05 mm pieces: no bridge (main lays one)
  2. control: the same track as one segment: no bridge, as before
  3. control: no track at all: the bridge is laid, as before
  4. control: the pieces on the OTHER layer serve nothing: bridge laid
  5. control: a run that branches on the way is not taken as served: bridge
     laid, as before (only an unbranched run is a split track)
  6. after the pass, the collinear merge joins the pieces: one segment
  7. snap_stub_gaps (#84), the first plane-cleanup pass, leaves alone an end
     that sits in a same-net via: with the bridge gone, the via end of a run
     that already reaches the pad is the only end of its layer there, and
     snap took it for a stub and laid a connector from the via to the pad
     (a 0.8 mm one ran 0.067 mm from #1279's sense trace on the region-join
     board in test_1279_sense_branch_paths). Control: the same end with no
     via under it is still snapped.

    python3 tests/test_via_pad_bridge_over_split_track.py
"""
import contextlib
import io
import os
import sys
import tempfile

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
for _d in ('py_router', 'rust_router', os.path.join('tests', 'oracle')):
    sys.path.insert(0, os.path.join(_ROOT, _d))

from constraint_agreement import write_board  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from pcb_modification import (close_soft_joints, merge_collinear_segments,  # noqa: E402
                              snap_stub_gaps)
from routing_config import GridRouteConfig  # noqa: E402

FAILS = []
W = 0.2
VIA = (10.0, 10.0)
PAD = (10.77, 10.0)


def check(cond, msg):
    print(('  ok   ' if cond else '  FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def pieces(layer='F.Cu', step=0.05):
    """The router's via->pad track: grid steps from the via centre, then the
    last short piece to the pad centre."""
    xs = [round(VIA[0] + i * step, 4) for i in range(int((PAD[0] - VIA[0]) / step) + 1)]
    if xs[-1] < PAD[0]:
        xs.append(PAD[0])
    return [(a, VIA[1], b, VIA[1], W, layer, 1) for a, b in zip(xs, xs[1:])]


def board(td, name, segs, via=True):
    path = os.path.join(td, name + '.kicad_pcb')
    write_board(path, segments=segs, vias=[(*VIA, 0.6, 0.3, 1)] if via else [], footprints=[
        {'ref': 'C1', 'x': PAD[0], 'y': PAD[1], 'net_id': 1, 'net_name': 'A',
         'size': 0.6}])
    return parse_kicad_pcb(path)


def cfg():
    return GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.05,
                           clearance=0.2, track_width=W)


def snap(pcb):
    added = []
    with contextlib.redirect_stdout(io.StringIO()):
        snap_stub_gaps(added, pcb, {1}, cfg())
    return [s for r in added for s in (r.get('new_segments') or [])]


def run(pcb):
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.05,
                          clearance=0.2, track_width=W)
    added = []
    with contextlib.redirect_stdout(io.StringIO()):
        close_soft_joints(added, pcb, {1}, cfg)
    return added, [s for r in added if r.get('cleanup') == 'via_pad_bridge'
                   for s in (r.get('new_segments') or [])]


def main():
    with tempfile.TemporaryDirectory() as td:
        print('1. the track in 0.05 mm pieces')
        segs = pieces()
        pcb = board(td, 'split', segs)
        _, got = run(pcb)
        check(len(segs) == 16, f'fixture: {len(segs)} pieces')
        check(got == [], f'no via->pad bridge over it (got {len(got)})')

        print('2. control: the track as one segment')
        _, got = run(board(td, 'one', [(*VIA, *PAD, W, 'F.Cu', 1)]))
        check(got == [], f'no bridge (got {len(got)})')

        print('3. control: no track')
        _, got = run(board(td, 'none', []))
        check(len(got) == 1, f'one bridge laid (got {len(got)})')

        print('4. control: the pieces on B.Cu, the pad on F.Cu')
        _, got = run(board(td, 'other', pieces('B.Cu')))
        check(len(got) == 1, f'one bridge laid (got {len(got)})')

        print('5. control: the run branches on the way')
        branch = [(10.4, 10.0, 10.4, 11.0, W, 'F.Cu', 1)]
        _, got = run(board(td, 'branch', pieces() + branch))
        check(len(got) == 1, f'one bridge laid (got {len(got)})')

        print('6. the collinear merge after the pass')
        pcb = board(td, 'merge', pieces())
        added, _ = run(pcb)
        with contextlib.redirect_stdout(io.StringIO()):
            merge_collinear_segments(added, pcb, {1})
        left = [s for s in pcb.segments if s.net_id == 1 and s.layer == 'F.Cu']
        check(len(left) == 1, f'the pieces join into one segment ({len(left)} left)')

        print('7. snap_stub_gaps: a run from the via round to the pad')
        # 0.4 wide, so the via centre is within snap's 1.5 x width (0.6) of
        # the pad edge (0.47); the run leaves the via away from the pad.
        dog = [(10.0, 10.0, 10.0, 10.6, 0.4, 'F.Cu', 1),
               (10.0, 10.6, 10.77, 10.6, 0.4, 'F.Cu', 1),
               (10.77, 10.6, 10.77, 10.0, 0.4, 'F.Cu', 1)]
        got = snap(board(td, 'dog', dog))
        check(got == [], f'no connector from the via end (got {len(got)})')
        got = snap(board(td, 'dog_novia', dog, via=False))
        check(len(got) == 1, f'control, no via: the end is snapped (got {len(got)})')

    if FAILS:
        print(f'\nFAILED ({len(FAILS)})')
        sys.exit(1)
    print('\nPASS')


if __name__ == '__main__':
    main()
