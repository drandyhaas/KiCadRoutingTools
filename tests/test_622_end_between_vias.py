#!/usr/bin/env python3
"""A lane whose own end stands BETWEEN ITS NEIGHBOURS' VIAS (plan_audit.check_static), read as the router lays it.

  python3 tests/test_622_end_between_vias.py

A part's pins stand in a row 0.4 mm apart: every second one's lane ends on a via, and the lane between two such vias
leaves its pin flat, its end level with them, 0.4 mm from each. On a made board of three such pins -- laid at several
places of the router's 0.025 mm grid, which falls on a real row anywhere -- this pins:

1. track 0.1, clearance 0.09 and 0.1, 0.45 mm vias: the lane's row stands 0.4 mm from both, the reach is 0.37 and 0.38 (pairs.via_stamp: about the via's
   own centre, to the hair a step between two cells may dip). The router lays the lane (connect), the copper clear, at EVERY place of the grid, and the
   audit has no finding of the plan's straight line, nor of the grid row the snap puts it on, wherever that joins the end. Rounded up to whole steps the ring was
   16.25 of them at 0.1, more than the 16 there are: a finding no solve moves, and the whole route's loop stopped on it in its first round;
2. clearance 0.125: the reach is 0.405 mm, more than there is. The router refuses the lane at its width, and the finding stands;
3. clearance 0.125, one of the two vias 0.15 mm further in under the part, the plan slanting 0.02 mm toward it to pass the
   other: each via read alone lets that line by, the two together leave no way out. The router refuses the lane, and
   the finding stands;
4. bent back toward one of the two vias before it is past them, the lane is a finding as before; midway through the same gap between two vias, with no end of
   its own there, it is none."""
import contextlib
import io
import math
import os
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import connect as cn  # noqa: E402
import plan_audit as pa  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

G, ROW, VIA, DRILL, TRACK, OPEN, CLOSED = 0.025, 0.4, 0.45, 0.2, 0.1, (0.1, 0.09), 0.125
HAIR = 0.005                                # (the lanes are planned and laid at the clearance and this)
END, FAR = -0.55, -4.0                      # the row's ends, from its pads' centres; the lane's other end
PHASES = [(i * 0.005, j * 0.005) for i in range(5) for j in range(5)]        # a grid step in both axes


def board(td, dx, dy, clearance):
    """the row's board, moved by (dx, dy): the lane's pin with its stub, its neighbours' with theirs and their vias"""
    pads = ''.join(f'\n    (pad "{n}" smd rect (at 0 {(n - 2) * ROW}) (size 0.7 0.2) (layers "F.Cu") '
                   f'(net {n} "N{n}"))' for n in (1, 2, 3))
    stubs = ''.join(f'\n  (segment (start {dx} {dy + (n - 2) * ROW}) (end {dx + END} {dy + (n - 2) * ROW}) '
                    f'(width 0.1) (layer "F.Cu") (net {n}))' for n in (1, 2, 3))
    vias = ''.join(f'\n  (via (at {dx + END} {dy + (n - 2) * ROW}) (size {VIA}) (drill {DRILL}) '
                   f'(layers "F.Cu" "B.Cu") (net {n}))' for n in (1, 3))
    edge = ''.join(f'\n  (gr_line (start {a} {b}) (end {c} {d}) (layer "Edge.Cuts") (width 0.1))' for a, b, c, d in
                   ((-8, -5, 4, -5), (4, -5, 4, 5), (4, 5, -8, 5), (-8, 5, -8, -5)))
    path = os.path.join(td, 'row.kicad_pcb')
    with open(path, 'w') as f:
        f.write(f'(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n'
                f'  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n'
                f'  (net 1 "N1")\n  (net 2 "N2")\n  (net 3 "N3")\n'
                f'  (footprint "ROW" (layer "F.Cu") (at {dx} {dy})\n'
                f'    (property "Reference" "U1" (at 0 0) (layer "F.SilkS")){pads})'
                f'{stubs}{vias}{edge}\n)\n')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path), cn.make_config(NS(source_path=None, board_info=NS(copper_layers=['F.Cu', 'B.Cu'])),
                                                     TRACK, clearance + HAIR, VIA, DRILL,
                                                     grid_step=G)


def audit(pcb, cfg, line, ends):
    """the audit's findings for the lane planned along the points `line` on F.Cu, its own ends the two of `ends`"""
    ctx = NS(cfg=cfg, pcb=pcb, pairs={}, byname={'N2': (2, None)}, net_key=lambda n: n, base_vias=pcb.vias,
             base_segments=pcb.segments)
    cor = NS(members=['N2'], teeth={'N2': ends[0]}, stubs={'N2': ends[1]},
             virtual_of=lambda _n: [(p, q, 'F.Cu') for p, q in zip(line, line[1:])])
    with contextlib.redirect_stdout(io.StringIO()):
        return pa.check_static(ctx, [cor])


def laid(pcb, cfg, a, b):
    """the router's lane from a to b on F.Cu at the config's own track (never narrowed): its segments, or None"""
    with contextlib.redirect_stdout(io.StringIO()):
        got = cn.connect(pcb, 2, a, 'F.Cu', b, 'F.Cu', cfg, margin=1.5)
    return None if got is None or got[1] or min(s.width for s in got[0]) < cfg.track_width - 1e-9 else got[0]


def gap(pcb, segs):
    """the least copper gap from the segments to the neighbours' vias"""
    return min(pa.dseg(v.x, v.y, (s.start_x, s.start_y), (s.end_x, s.end_y)) - v.size / 2 - s.width / 2
               for s in segs for v in pcb.vias)


def main():
    fails, refusals = [], 0
    on = lambda p: tuple(round(c / G) * G for c in p)
    with tempfile.TemporaryDirectory() as td:
        for dx, dy in PHASES:
            at = f'the grid {dx:.3f}, {dy:.3f} off'
            end, far = (dx + END, dy), (dx + FAR, dy)
            for clr in OPEN:
                pcb, cfg = board(td, dx, dy, clr)
                segs = laid(pcb, cfg, end, far)
                if not segs or gap(pcb, segs) < clr - 1e-6:
                    fails.append(f'1: {at}, clearance {clr}: the router lays no lane clear of the vias: '
                                 f'{None if not segs else round(gap(pcb, segs), 4)}')
                for what, line in (('the planned line', [far, end]), ('the snapped row', [on(far), on(end), end]),
                                   ('a row joined to the end from a step out', [on(far), on((end[0] - G, dy)), end])):
                    rows = audit(pcb, cfg, line, (far, end))
                    if rows:
                        fails.append(f'1: {at}, clearance {clr}: a finding of {what} the router lays: {rows}')
            shut, scfg = board(td, dx, dy, CLOSED)
            if laid(shut, scfg, end, far):
                fails.append(f'2: {at}: the router lays the lane through the gap its ring closes')
            # (a line that IS a grid row is a quarter step short of that ring: a near-miss, no finding, before and now)
            if (dx or dy) and not audit(shut, scfg, [far, end], (far, end)):
                fails.append(f'2: {at}: no finding of a gap the ring closes')
            set_back = next(v for v in shut.vias if v.net_id == 3)
            set_back.x += 0.15
            slant = [far, (dx + END - 0.28, dy), (dx + END - 0.09, dy + 0.02), end]
            refused = not laid(shut, scfg, end, far)
            refusals += refused
            if refused and not audit(shut, scfg, slant, (far, end)):
                fails.append(f'3: {at}: no finding of a slant between a via beside the end and one set back')
            # (bent back: out to 0.1 mm from its end and across toward the first via's row)
            if not audit(pcb, cfg, [far, (dx + END - 0.1, dy - ROW), (dx + END - 0.1, dy), end], (far, end)):
                fails.append(f'4: {at}: no finding of a lane bent back onto a via beside its end')
        # (the same gap, passed by a lane that ends elsewhere: legal copper, and no finding)
        dx, dy = 0.01, 0.01
        pcb, cfg = board(td, dx, dy, OPEN[0])
        pcb.segments = [s for s in pcb.segments if s.net_id != 2]
        rows = audit(pcb, cfg, [(dx + FAR, dy), (dx + 3.0, dy)], ((dx + FAR, dy), (dx + 3.0, dy)))
        if rows:
            fails.append(f'4: a finding of a lane midway through the gap with no end of its own there: {rows}')
    if not refusals:
        fails.append('BROKEN TEST: the router refuses no lane beside the via set back')
    for f in fails[:12]:
        print(f'  FAIL: {f}')
    if fails:
        print(f'FAIL: {len(fails)}')
        return 1
    print(f'PASS: a lane ending between its neighbours\' vias is read as the router lays it, at {len(PHASES)} places of '
          f'the grid')
    return 0


if __name__ == '__main__':
    sys.exit(main())
