#!/usr/bin/env python3
"""A track pulled straight keeps the branches that end on it: none is left beside it (#2300).

  python3 tests/test_a_branch_stays_on_its_track.py

The board: a trunk goes from where two others end, (10, 10), 0.2 mm to the right and then down to its pad; without that jog it is
0.28 mm shorter. A branch ends on the jog, nearer to the trunk's end than a track is wide. A new way that leaves (10, 10) the other
way had left it beside the trunk: joined still, by 0.05 mm or 0.01 of a track of 0.2, so that no check found anything.

1. BRANCH: it ends on the middle of the trunk afterwards, 0.15 or 0.19 mm along the jog, by the last look (pull_straight.py) and by the
   clean-up of a route step, which calls the same function;
2. ALONE: without the branch the jog goes, by both, as before;
3. AT THE END: nor does a branch that ends just where the trunk begins hold anything;
4. ON BOTH: one that ends on a trunk where the new way goes as well holds nothing either.
"""
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from pcb_modification import _pt_seg_dist, smooth_octolinear_chains      # noqa: E402
from run_utils import evidence, tool                                     # noqa: E402

N, BAD = [0], []
TRUNK = [((10, 10), (10.2, 10)), ((10.2, 10), (10.2, 13.5)), ((10.2, 13.5), (9.7, 14))]
DETOUR = [((10, 10), (10.2, 10)), ((10.2, 10), (10.2, 12)), ((10.2, 12), (10, 12)), ((10, 12), (10, 14))]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def board(path, branch=(), trunk=TRUNK):
    """the trunk, the two tracks that end where it begins, and the BRANCH [(from, to)], each with a pad at its far end"""
    tracks = [((5, 10), (10, 10)), ((10, 6), (10, 10)), *trunk, *branch]
    pads = [(5, 10), (10, 6), trunk[-1][1], *(b for _a, b in branch)]
    text = ['(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")',
            '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))', '(net 0 "") (net 1 "N")',
            '(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))']
    text += [f'(footprint "p" (layer "F.Cu") (at {x} {y}) (property "Reference" "P{k}" (at 0 0) (layer "F.Fab")) '
             '(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "N")))' for k, (x, y) in enumerate(pads)]
    text += [f'(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.2) (layer "F.Cu") (net 1))' for a, b in tracks]
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(text) + ')\n')
    return path


def last_look(src):
    dst = src[:-len('.kicad_pcb')] + '_out.kicad_pcb'
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), src, dst], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode or 'Traceback' in r.stderr:
        raise AssertionError(f'BROKEN TEST: pull_straight.py\n{r.stdout[-800:]}{r.stderr[-1500:]}')
    corners = re.findall(r'corners (\d+) -> (\d+)', r.stdout)
    return parse_kicad_pcb(evidence(dst, 'the last look')), int(corners[-1][0]) - int(corners[-1][1])


def clean_up(src):
    pcb = parse_kicad_pcb(src)
    before = len(pcb.segments)
    smooth_octolinear_chains([], pcb, clearance=0.1)
    return pcb, before - len(pcb.segments)


def beside(pcb, end):
    """how far the END of the branch is from the middle of the nearest other track"""
    return min((_pt_seg_dist(*end, s.start_x, s.start_y, s.end_x, s.end_y) for s in pcb.segments
                if min(math.dist(end, (s.start_x, s.start_y)), math.dist(end, (s.end_x, s.end_y))) > 1e-6), default=9.0)


with tempfile.TemporaryDirectory(prefix='branch_') as td:
    for by, ways in (('the last look', last_look), ("a route step's clean-up", clean_up)):
        stem = os.path.join(td, by.split()[1])
        for along in (0.15, 0.19):
            end = (10 + along, 10)
            pcb, _less = ways(board(f'{stem}_{along}.kicad_pcb', [(end, (13 + along, 7))]))
            check(f'1. {by}: a branch {along} mm along the jog ends on the trunk', beside(pcb, end) < 0.002, f'{beside(pcb, end):.3f} mm beside it')
        _pcb, less = ways(board(stem + '_alone.kicad_pcb'))
        check(f'2. {by}: without a branch the jog goes', less > 0, str(less))
        _pcb, less = ways(board(stem + '_end.kicad_pcb', [((10, 10), (13, 7))]))
        check(f'3. {by}: a branch that ends where the trunk begins holds nothing', less > 0, str(less))
        pcb, less = ways(board(stem + '_both.kicad_pcb', [((10, 13), (13, 13))], DETOUR))
        check(f'4. {by}: nor one that ends where the new way goes as well', less > 0 and beside(pcb, (10, 13)) < 0.002, f'{less} {beside(pcb, (10, 13))}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
