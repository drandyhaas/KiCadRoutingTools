#!/usr/bin/env python3
"""#1838: check_drc compares every same-layer track pair within reach,
wherever the lines of the grid fall that it looks for neighbours by.

A track was once filed under the cells its centreline was SAMPLED in, and a
query read those cells alone: two tracks either side of an even-millimetre line
were never compared, and a diagonal could clip a cell's corner between two
samples and miss a track filed there.

Checks (no routing):
  1. a board with three N/M pairs 0.05 mm apart under a 0.2 mm class -- one
     inside a cell of 2 mm, one straddling y = 102, one a diagonal clipping a
     cell's corner -- grades three segment-segment rows, each of which
     kicad-cli 10.0.6 reports on the same board;
  2. of 4000 random pairs, strewn over a board, each closer than 0.8 mm has its
     row, at its own distance, and no other has one.

    python3 tests/test_1838_spatial_index_reach.py
"""
import json
import math
import os
import random
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from run_utils import check, evidence  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
FAILS = []
_U = [0]


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def _seg(x0, y0, x1, y1, net):
    _U[0] += 1
    return (f' (segment (start {x0} {y0}) (end {x1} {y1}) (width 0.15) (layer "F.Cu") '
            f'(net {net}) (uuid "b0000000-0000-0000-0000-{_U[0]:012d}"))\n')


#: N/M pairs, each 0.05 mm apart edge to edge (0.062 for the diagonal);
#: name -> (the N track's start, the M track's start), as the rows give them
PAIRS = {
    'in_cell': ((109, 100.9), (109, 101.1)),
    'straddle': ((99, 101.9), (99, 102.1)),         # either side of y = 102
    # x + y = 204.5 crosses the cell (102..104, 102..104) only near its
    # corner, between the old samples at t = 1/3 and 2/3
    'corner': ((101, 103.5), (102.4, 102.4)),
}
BOARD = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
         ' (general (thickness 1.6) (legacy_teardrops no))\n (paper "A4")\n'
         ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
         ' (setup (pad_to_mask_clearance 0))\n (net 0 "") (net 1 "N") (net 2 "M")\n'
         ' (gr_rect (start 90 90) (end 130 110) (stroke (width 0.05) (type default)) '
         '(fill no) (layer "Edge.Cuts") (uuid "e0000000-0000-0000-0000-000000000001"))\n'
         + _seg(109, 100.9, 111, 100.9, 1) + _seg(109, 101.1, 111, 101.1, 2)
         + _seg(99, 101.9, 101, 101.9, 1) + _seg(99, 102.1, 101, 102.1, 2)
         + _seg(101, 103.5, 103.5, 101, 1) + _seg(102.4, 102.4, 103.5, 102.4, 2)
         + ')\n')
PRO = {'board': {'design_settings': {'rules': {'min_clearance': 0.0, 'min_track_width': 0.1}}},
       'net_settings': {'meta': {'version': 4},
                        'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.15}],
                        'netclass_patterns': []}}


def _pt(x, y):
    return (round(float(x), 3), round(float(y), 3))


def board(td):
    print("1. three close pairs, one per way the grid can part them")
    pcb = os.path.join(td, 'b.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(BOARD)
    with open(os.path.join(td, 'b.kicad_pro'), 'w', encoding='utf-8') as fh:
        json.dump(PRO, fh)
    out = os.path.join(td, 'drc.json')
    check(PY + [os.path.join(REPO, 'py_router', 'check_drc.py'), evidence(pcb, 'the board'),
                '--json', out, '--max-print', '0'], code=1, refuse='DRC VIOLATIONS')
    with open(evidence(out, 'the --json document'), encoding='utf-8') as fh:
        doc = json.load(fh)
    names = {frozenset(_pt(*p) for p in v): k for k, v in PAIRS.items()}
    got = sorted(names.get(frozenset((_pt(*v['loc1'][:2]), _pt(*v['loc2'][:2]))), '?')
                 for v in doc['items'] if v['type'] == 'segment-segment')
    # kicad-cli 10.0.6 on this board: three `clearance` errors, one per pair
    ok(got == sorted(PAIRS), f"one segment-segment row per pair: {got}")


def random_pairs(td):
    print("2. random pairs within reach are found")
    from check_drc import run_drc
    from geometry_utils import segment_to_segment_distance as dist, segments_intersect
    rnd = random.Random(1838)
    apart, clr, text, want, n = 30.0, 0.8, [], {}, 4000
    for k in range(n):
        cx, cy = 20 + apart * (k % 64), 20 + apart * (k // 64)
        two = []
        for net in (1, 2):
            x, y = cx + rnd.uniform(-2, 2), cy + rnd.uniform(-2, 2)
            a, ln = rnd.uniform(0, math.pi), rnd.uniform(0.1, 5)
            e = [round(v, 6) for v in (x, y, x + ln * math.cos(a), y + ln * math.sin(a))]
            w = round(rnd.uniform(0.1, 0.6), 3)
            two.append((e, w))
            text.append(f' (segment (start {e[0]} {e[1]}) (end {e[2]} {e[3]}) (width {w}) (layer "F.Cu") (net {net}) '
                        f'(uuid "c0000000-0000-0000-{net:04d}-{k:012d}"))\n')
        (a, wa), (b, wb) = two
        gap = dist(*a, *b) - (wa + wb) / 2
        if segments_intersect(*a, *b):
            want[k] = None              # they cross
        elif gap < clr - 1e-6:
            want[k] = clr - gap
        elif gap < clr + 1e-6:
            raise AssertionError('BROKEN TEST: a pair at just the clearance')
    path = os.path.join(td, 'strewn.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(BOARD[:BOARD.index(' (gr_rect')] + ''.join(text) + ')\n')
    rows = run_drc(path, clr, check_sizes=False, clearance_margin=0.0, quiet=True, print_summary=False)
    got = {}
    for v in rows:
        if v['type'] in ('segment-segment', 'segment-crossing'):
            x, y = v['loc1'][:2]
            k = round((x - 20) / apart) + 64 * round((y - 20) / apart)
            # (an end that just touches the other track is a crossing, too)
            got[k] = v.get('overlap_mm') or got.get(k)
    wrong = [k for k in want if k not in got or want[k] is not None and abs(want[k] - got[k]) > 2e-6]
    ok(len(want) > 1000 and not wrong, f"{len(want)} of {n} pairs are closer than their clearance, {len(wrong)} missed or "
       f"at another distance {wrong[:3]}")
    ok(not set(got) - set(want), f"no row for any other pair: {sorted(set(got) - set(want))[:3]}")


def main():
    with tempfile.TemporaryDirectory() as td:
        board(td)
        random_pairs(td)
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
