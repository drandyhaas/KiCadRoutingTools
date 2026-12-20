#!/usr/bin/env python3
"""#2224: a pin-pair length does not depend on where a run's segments are split.

The pin-pair walk joined its two end pads at no cost wherever a track node
touched them, so a joint on an end pad's edge or inside it started (or
ended) the walk there: one straight 10 mm lane between two 2 x 1 mm pads
read 10, 9 or 8 mm by where its segment was split, and two equal lanes could
carry a millimetre of skew. Now a node where a run only goes on -- two track
pieces meeting, a joint or a bend -- is charged its straight distance to the
pad's centre, the hop KiCad measures for a run that ends at the pad's
anchor, and the run is cut where it crosses the pad's outline. A track END
(the run measured as drawn, as KiCad measures a run to its end) and a branch
point still join the pad free.

Rows (in memory, two 2 x 1 mm SMD pads, centres at x = 0 and x = 10):
  SPLITS   one straight centre-to-centre lane, unsplit and split at the
           midpoint, at one or both pad edges, inside a pad, and reversed:
           10 mm every time
  ROTATED  the far pad tilted 60 degrees: split where the lane crosses its
           outline (x = 10 - 0.5 / sin 60) and inside it: 10 mm
  GRAZE    a joint just outside the far pad whose round end touches it, the
           run going on to the centre: 10 mm (it read 8.95)
  ENDS     a run ending inside the far pad off its centre, and one ending
           just outside it with its round end touching: measured as drawn,
           split or not (9.5 and 8.95 mm)
  DETOUR   control: a real detour is charged (10 + 2 x 1 mm), split or not
  BRANCH   control: a stub branching off the lane between the pads is not
           on the path (10 mm)
  OPEN     control: a lane with a gap still reads None
and on a board file, `board_score --length-groups` in pin_pair mode with
named pads: two equal lanes, one split at a pad edge, grade spread 0 and
pass, measured between the pads named.

    python3 tests/test_2224_pin_pair_split_invariant.py
"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'py_tools'))
import run_utils  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment  # noqa: E402
from net_queries import net_match_length  # noqa: E402

failures = []
W = 0.16                      # track width: a round end reaches 0.08 mm


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def near(got, want):
    return got is not None and abs(got - want) <= 1e-6


def length(runs, rot=0.0):
    """The pin-pair length J1.1 -> J2.1 of the runs (each a list of points,
    joined in order), between two 2 x 1 mm pads at (0, 0) and (10, 0), the
    far one tilted `rot` degrees."""
    pads = [Pad(pad_number='1', net_id=1, net_name='N', shape='rect',
                global_x=x, global_y=0, local_x=0, local_y=0,
                size_x=2, size_y=1, layers=['F.Cu'], drill=0,
                pad_type='smd', component_ref=ref, rect_rotation=r)
            for x, ref, r in [(0, 'J1', 0.0), (10, 'J2', rot)]]
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                    width=W, layer='F.Cu', net_id=1)
            for run in runs for a, b in zip(run, run[1:])]
    board = PCBData(board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'},
                                         copper_layers=['F.Cu', 'B.Cu']),
                    nets={1: Net(net_id=1, name='N')}, footprints={},
                    segments=segs, vias=[], pads_by_net={1: pads})
    return net_match_length(board, 1, mode='pin_pair', pads=['J1.1', 'J2.1'])


def line(*xs):
    return [[(x, 0) for x in xs]]


def in_memory():
    print('1. a straight lane reads its length however it is split')
    for label, xs in (('unsplit', (0, 10)),
                      ('split at the midpoint', (0, 5, 10)),
                      ("split at the far pad's edge", (0, 9, 10)),
                      ("split at both pads' edges", (0, 1, 9, 10)),
                      ('split inside the near pad', (0, 0.5, 10)),
                      ('split at the edge, drawn far to near', (10, 9, 0))):
        got = length(line(*xs))
        check(f'SPLITS: {label} {list(xs)}: 10 mm', near(got, 10.0), str(got))

    edge = 10 - 0.5 / math.sin(math.radians(60))
    for label, xs in (('unsplit', (0, 10)),
                      (f'split where it crosses the outline (x = {edge:.4f})',
                       (0, edge, 10)),
                      ('split inside it', (0, 9.8, 10))):
        got = length(line(*xs), rot=60.0)
        check(f'ROTATED: the far pad tilted 60 degrees, {label}: 10 mm',
              near(got, 10.0), str(got))

    got = length(line(0, 8.95, 10))
    check('GRAZE: a joint 0.05 mm outside the far pad, its round end touching '
          'it, the run going on to the centre: 10 mm, not 8.95',
          near(got, 10.0), str(got))

    print('2. a run that ends in or on the pad is measured as drawn')
    for label, xs, want in (
            ('ending inside the far pad off its centre', (0, 9.5), 9.5),
            ('the same, split at the pad edge', (0, 9, 9.5), 9.5),
            ('the same, split at the midpoint', (0, 5, 9.5), 9.5),
            ('ending 0.05 mm short of the far pad, its round end touching',
             (0, 8.95), 8.95),
            ('the same, split', (0, 4, 8.95), 8.95)):
        got = length(line(*xs))
        check(f'ENDS: {label} {list(xs)}: {want} mm', near(got, want), str(got))

    print('3. the controls')
    detour = [(0, 0), (4, 0), (4, 1), (6, 1), (6, 0), (10, 0)]
    got = length([detour])
    check('DETOUR: a 1 mm jog each way on the lane is charged: 12 mm',
          near(got, 12.0), str(got))
    got = length([detour[:-1] + [(9, 0), (10, 0)]])
    check('DETOUR: the same split at the far pad\'s edge: 12 mm',
          near(got, 12.0), str(got))
    got = length([[(0, 0), (10, 0)], [(5, 0), (5, 3)]])
    check('BRANCH: a stub branching off between the pads is not on the path: '
          '10 mm', near(got, 10.0), str(got))
    got = length([[(0, 0), (4, 0)], [(6, 0), (10, 0)]])
    check('OPEN: a lane with a gap still reads None', got is None, str(got))


def graded():
    print('4. board_score grades two equal lanes, one split at a pad edge')
    td = tempfile.mkdtemp(prefix='krt2224_')
    rb = RoutingBoard(w=40, h=30)
    for net, y in (('L1', 10), ('L2', 20)):
        rb.pad(f'A_{net}', 10, y, net, sx=2.0, sy=1.0)
        rb.pad(f'B_{net}', 30, y, net, sx=2.0, sy=1.0)
    rb.seg(10, 10, 30, 10, 'L1', w=W)
    rb.seg(10, 20, 29, 20, 'L2', w=W)            # split at B_L2's edge
    rb.seg(29, 20, 30, 20, 'L2', w=W)
    board = os.path.join(td, 'b.kicad_pcb')
    with open(board, 'w', encoding='utf-8') as fh:
        fh.write(rb.text())
    run_utils.evidence(board)
    pads = {'L1': ['A_L1.1', 'B_L1.1'], 'L2': ['A_L2.1', 'B_L2.1']}
    groups = os.path.join(td, 'groups.json')
    with open(groups, 'w', encoding='utf-8') as fh:
        json.dump({'LANES': {'nets': ['L1', 'L2'], 'mode': 'pin_pair',
                             'tolerance_mm': 0.127, 'pads': pads}}, fh)
    import board_score
    with contextlib.redirect_stdout(io.StringIO()):
        res = board_score.score_length(board, groups, include_lengths=True)
    g = (res.get('groups') or {}).get('LANES') or {}
    lengths = g.get('lengths_mm') or {}
    check('the two lanes read one length, 20 mm',
          near(lengths.get('L1'), 20.0) and near(lengths.get('L2'), 20.0),
          json.dumps(g)[:300])
    check('spread 0 and pass, at a 0.127 mm tolerance',
          g.get('spread_mm') == 0.0 and g.get('pass') is True
          and res.get('count') == 0, json.dumps(g)[:300])
    check('measured between the pads named',
          g.get('measured_pads') == pads, json.dumps(g)[:300])


def main():
    in_memory()
    graded()
    if failures:
        print(f'FAIL: {len(failures)}: ' + '; '.join(failures))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
