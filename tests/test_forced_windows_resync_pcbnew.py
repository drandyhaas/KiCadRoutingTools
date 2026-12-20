#!/usr/bin/env python3
"""A pad its part's copper covers stays reachable on the GUI's second step:
the forced pad windows are dropped with the copper a live re-sync replaces.

A part whose copper shape covers one of its pads and touches a pad of another
net (a printed antenna's feed) is reached through a window of the shape: the
pieces of the shape along the covered pad are lifted for the pad's net
(check_drc.graphic_own_pad_nets, from forced_pad_windows, which the obstacle
map reads). forced_pad_windows remembers its answer on the PCBData, holding
the very piece objects it lifts. The GUI keeps one PCBData across its steps
and re-reads the copper before each (kicad_parser.resync_live_copper), which
replaces every piece with a new object; the windows were not among the memos
it drops, so from the second step on they lifted pieces that were no longer
on the board and the covered pad was sealed on the GUI only (the CLI runs
each step in a fresh process).

In KiCad's bundled python: the live build lifts the pieces along the covered
pad, as the text parser's board does; after resync_live_copper the live board
still lifts as many of its CURRENT pieces, and none it no longer holds.

Exits 77 (SKIP) only when KiCad's bundled python cannot be found.

    python3 tests/test_forced_windows_resync_pcbnew.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import uuid

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import evidence  # noqa: E402
from kicad_exact_fill import find_kicad_python  # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77


def board_text():
    """Part U1: pad 1 (net A) 0.5 x 0.5 at its origin, wholly under a filled
    polygon that also covers part of pad 2 (net B) 0.9 x 0.5; a test point of
    each net off the part."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) '
         '(3 "B.Mask" user) (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "A")', '\t(net 2 "B")',
         f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at 105 105)',
         f'\t\t(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         '\t\t(fp_poly (pts (xy -0.25 -0.25) (xy 2.55 -0.25) (xy 2.55 2.0) (xy -0.25 2.0)) '
         f'(stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{U()}"))',
         f'\t\t(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 1 "A") (uuid "{U()}"))',
         f'\t\t(pad "2" smd rect (at 2.1 -0.2) (size 0.9 0.5) (layers "F.Cu" "F.Mask") (net 2 "B") '
         f'(uuid "{U()}"))',
         '\t)']
    for ref, x, nid, net in (('TP1', 105.0, 1, 'A'), ('TP2', 109.5, 2, 'B')):
        L += [f'\t(footprint "synth:TP" (layer "F.Cu") (uuid "{U()}") (at {x} 101)',
              f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") '
              f'(net {nid} "{net}") (uuid "{U()}"))', '\t)']
    for (a, b), (c, d) in (((99, 99), (111, 99)), ((111, 99), (111, 110)),
                           ((111, 110), (99, 110)), ((99, 110), (99, 99))):
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    return '\n'.join(L) + '\n'


#: Runs in KiCad's python: prints one RESULT line.
PROBE = r'''
import contextlib, io, json, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
import check_drc as CD
from kicad_parser import parse_kicad_pcb, build_pcb_data_from_board, resync_live_copper

path = sys.argv[2]


def windowed(p):
    """(the board's current pieces the lift opens for a covered pad, the lifted ids it no longer holds)"""
    lift = CD.graphic_own_pad_nets(p)
    now = {id(s) for s in p.segments}
    return (sum(1 for s in p.segments if id(s) in lift.windowed),
            sum(1 for i in lift.windowed if i not in now))


with contextlib.redirect_stdout(io.StringIO()):
    text = parse_kicad_pcb(path)
    board = pcbnew.LoadBoard(path)
    live = build_pcb_data_from_board(board)
    t = windowed(text)
    first = windowed(live)
    resync_live_copper(live, board)
    second = windowed(live)
print('RESULT ' + json.dumps({'text': t, 'first': first, 'second': second}))
'''


def main():
    kpy = find_kicad_python()
    if kpy is None:
        print("SKIP: KiCad's bundled python not found")
        return SKIP_EXIT
    d = tempfile.mkdtemp(prefix='tfwr_')
    try:
        src = os.path.join(d, 'covered.kicad_pcb')
        with open(src, 'w', encoding='utf-8', newline='\n') as f:
            f.write(board_text())
        evidence(src, 'the covered-pad board')
        r = subprocess.run([kpy, '-c', PROBE, os.path.join(ROOT, 'py_router'), src],
                           capture_output=True, text=True, timeout=240)
        got = None
        for line in r.stdout.splitlines():
            if line.startswith('RESULT '):
                got = json.loads(line[len('RESULT '):])
        if r.returncode != 0 or not got:
            print(f'BROKEN TEST: the pcbnew probe gave no result (exit {r.returncode}):\n'
                  f'{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
            return 2
        fails = []

        def ck(name, cond, detail=''):
            print(f"  {'PASS' if cond else 'FAIL'}  {name}" + ('' if cond else f'  [{detail}]'))
            if not cond:
                fails.append(name)

        t, first, second = got['text'], got['first'], got['second']
        ck('the fixture: the text path lifts the pieces along the covered pad', t[0] > 0, str(t))
        ck('the live build lifts as many, all of them on the board', first == t, f'{first} vs {t}')
        ck('after resync_live_copper the live board lifts as many of its current pieces',
           second[0] == t[0], f'{second[0]} vs {t[0]}')
        ck('   ...and none it no longer holds', second[1] == 0, f'{second[1]} stale')
        print(f'{4 - len(fails)}/4 checks passed')
        return 1 if fails else 0
    finally:
        shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
