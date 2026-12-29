#!/usr/bin/env python3
"""pull_straight: a track drawn the other way, its start where its end was, comes out the same (from #2285).

  python3 tests/test_pull_straight_either_way.py

The step sorted the tracks, so their order in the file did not matter, but it walked each run from the start of its first track. Where
two ways were as long and had as many corners (along, then 45 degrees, or the other way round), the way the track was drawn picked one:
csi_d0_clk_routed came out with 4 tracks different, u30_crop and orangecrab_ext_pll with 16 and 10. KiCad keeps the direction a track was
drawn in, so the same copper drawn by hand the other way, or saved by another tool, came out different. Each track now starts at the end
that sorts first before anything is asked.

For three routed boards of the repository, each as it is, with every track turned, and with every track turned and the tracks in another
order: the same tracks come out, and some were pulled.
"""
import contextlib
import io
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import pull_straight as PS                                               # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def tracks(pcb):
    return {(pcb.nets[s.net_id].name, s.layer, round(s.width, 4),
             *sorted(((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))))) for s in pcb.segments}


def pulled(board, turn=False, seed=None):
    """the tracks of BOARD after the step, read as it is, with each track drawn the other way (TURN), in another order (SEED)"""
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(board)
        for s in pcb.segments if turn else ():
            if not getattr(s, 'arc', 0):
                s.start_x, s.start_y, s.end_x, s.end_y = s.end_x, s.end_y, s.start_x, s.start_y
        if seed is not None:
            random.Random(seed).shuffle(pcb.segments)
        was = tracks(pcb)
        PS.pull(pcb, board)
    return was, tracks(pcb)


for rel in ('tests/fixtures/1798/csi_d0_clk_routed.kicad_pcb', 'tests/fixtures/1067/u30_crop.kicad_pcb', 'kicad_files/orangecrab_ext_pll.kicad_pcb'):
    board, name = os.path.join(ROOT, rel), os.path.basename(rel)[:-len('.kicad_pcb')]
    was, got = pulled(board)
    check(f'{name}: some tracks are pulled', got != was, f'{len(was)} tracks, none changed')
    for what, how in (('each track drawn the other way', dict(turn=True)), ('turned and in another order', dict(turn=True, seed=3))):
        _was, other = pulled(board, **how)
        check(f'{name}: {what}, the same tracks come out', other == got, f'{len(got ^ other)} differ')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
