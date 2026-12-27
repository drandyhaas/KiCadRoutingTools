#!/usr/bin/env python3
"""The dead track behind a corner goes, though a route left just before it.

An escape runs from its pad at 45 degrees to a corner and on for 4 mm. The route
leaves it on the slanted piece, 0.07 mm before the corner, so the 4 mm are dead.
Without them the slanted piece ends in a tail of 0.07 mm whose round end the
route's covers: to the sweep that was a soft joint, two ends held by their caps
alone, and it put the 4 mm back. But the two tracks meet on the centre line. The
tail is cut off at that point (sweep_dead_ends, cut_tails).

Rows: an escape this run laid (shortened in place), one of the input (the old
piece is stripped, a shortened copy written), a locked one (nothing is touched),
and a caller that cuts no tails (the 4 mm stay, as before).

    python3 tests/test_dead_track_behind_a_corner.py
"""
import os
import sys
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def swept(run=True, locked=False, **kw):
    from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment
    from pcb_modification import _soft_joint_pairs, sweep_dead_ends
    at = [(0, 0), (1, 1), (5, 1)]                                   # the pad, the corner, the dead end
    way = [(0.95, 0.95), (0.9, 0.95), (0.9, 4)]                     # the route, from the slanted piece on
    escape = [Segment(*a, *b, 0.1, 'F.Cu', 1, locked=locked) for a, b in zip(at, at[1:])]
    route = [Segment(*a, *b, 0.1, 'F.Cu', 1) for a, b in zip(way, way[1:])]
    pads = [Pad(pad_number=str(k), net_id=1, net_name='A', global_x=x, global_y=y, local_x=0, local_y=0, size_x=.4,
                size_y=.4, shape='circle', layers=['F.Cu'], drill=0, component_ref=f'R{k}')
            for k, (x, y) in enumerate(((0, 0), (0.9, 4)))]
    pcb = PCBData(board_info=BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'], board_bounds=(-9, -9, 9, 9)),
                  nets={1: Net(1, 'A', pads)}, footprints={}, vias=[], segments=escape + route,
                  pads_by_net={1: pads}, zones=[])
    results = [{'new_segments': (escape if run else []) + route, 'new_vias': []}]
    _n, _v, strip = sweep_dead_ends(results, pcb, {1}, **kw)
    ends = lambda s: sorted([(round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))])  # noqa: E731
    return NS(board=sorted(map(ends, pcb.segments)), strip=sorted(map(ends, strip)),
              written=sorted(ends(s) for r in results for s in r['new_segments']),
              soft=len(_soft_joint_pairs(pcb.segments, [], pads)))


def main():
    route = [[(0.9, 0.95), (0.9, 4)], [(0.9, 0.95), (0.95, 0.95)]]
    short, whole = [(0, 0), (0.95, 0.95)], [[(0, 0), (1, 1)], [(1, 1), (5, 1)]]
    got = swept(cut_tails=True)
    ok("the run's: the dead track gone, the slanted piece ends where the route leaves it",
       got.board == sorted([short] + route) == got.written and not got.strip and not got.soft, str(got))
    got = swept(run=False, cut_tails=True)
    ok("the input's: both old pieces stripped, the short one written",
       got.board == sorted([short] + route) == got.written and got.strip == whole and not got.soft, str(got))
    for what, kw in (('a locked escape stays as it is', dict(run=False, locked=True, cut_tails=True)),
                     ('no tails cut: the dead track stays rather than a soft joint', {})):
        got = swept(**kw)
        ok(what, got.board == sorted(whole + route) and not got.strip and not got.soft, str(got))
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
