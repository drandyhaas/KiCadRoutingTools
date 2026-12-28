#!/usr/bin/env python3
"""The joint plan leaves out the pads that stand off the board (plan_together).

A board may come with parts beside its outline, not placed yet. route.py names
their pads and draws nothing toward them (#291); the plan read them on its
grid, which covers the board, and a pad past the end of a row was a cell of the
next row. It planned a way to that cell and drew the last piece of it to the
pad: on one board a ground track of 165 mm, across the whole of it and over 29
pads of other nets.

  1. a net with two pads on the board and one beside it, and a poured net with a
     plated pad beside the board: every track of the run stays on the board, the
     pads on it are joined, no two nets touch;
  2. the first net is planned, and counts as laid in part, not whole: the pad
     beside the board is open still;
  3. the same board without the pads beside it: planned whole (control).

    python3 tests/test_plan_pads_off_the_board.py
"""
import contextlib
import io
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_865_clearance_by_kind as kinds                       # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def run(td, beside):
    """(the log, the routed board) of a 40 x 40 mm board: the nets A and B across it, C poured on the back; with BESIDE a pad of A, and a plated one of C, off it"""
    import subprocess
    import run_utils
    from kicad_parser import parse_kicad_pcb
    pads = [(x, y, 'smd', 0.6, n) for n, y in ((1, 10), (2, 14)) for x in (8, 32)] + [(x, y, 'smd', 0.3, 3) for x, y in ((12, 22), (20, 26), (28, 30))]
    if beside:
        pads += [(70, 10, 'smd', 0.6, 1), (62, 26, 'plated', 1.2, 3), (64, 22, 'plated', 1.2, 3)]
    path = kinds.write(os.path.join(td, f'b{int(beside)}.kicad_pcb'), None, pads=pads, pour='B.Cu')
    out = path[:-len('.kicad_pcb')] + '_out.kicad_pcb'
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), path, out, '--nets', 'A', 'B', 'C', '--layers', 'F.Cu', 'B.Cu',
                        '--track-width', '0.2', '--clearance', '0.1'], capture_output=True, text=True, encoding='utf-8', errors='replace')
    with contextlib.redirect_stdout(io.StringIO()):
        return r.stdout, parse_kicad_pcb(run_utils.evidence(out, 'the routed board'))


def joined(pcb, name):
    """the pads of the net on the board that its copper joins to its first pad, and how many there are"""
    from check_connected import check_net_connectivity
    nid = next(i for i, n in pcb.nets.items() if n.name == name)
    its = lambda rows: [x for x in rows if x.net_id == nid]                                       # noqa: E731
    pads = [p for p in pcb.nets[nid].pads if p.global_x <= 40]
    r = check_net_connectivity(nid, its(pcb.segments), its(pcb.vias), pads, its(pcb.zones), pcb_data=pcb)
    return len(pads) - len(r['disconnected_pads']), len(pads)


def main():
    with tempfile.TemporaryDirectory() as td:
        for beside in (True, False):
            log, pcb = run(td, beside)
            print('pads beside the board' if beside else 'the same without them')
            off = [(round(s.start_x, 1), round(s.start_y, 1), round(s.end_x, 1), round(s.end_y, 1), pcb.nets[s.net_id].name) for s in pcb.segments
                   if not all(0 <= v <= 40 for v in (s.start_x, s.start_y, s.end_x, s.end_y))]
            ok('every track stays on the board', not off, off)
            got = {n: joined(pcb, n) for n in 'ABC'}
            ok('the pads on the board are joined', all(a == b for a, b in got.values()), got)
            plan = re.search(r'Plan: (\d+) of (\d+) net\(s\) routed.*', log)
            ok('A planned in part, B whole' if beside else 'both planned whole',
               plan and plan.group(1, 2) == (('1', '2') if beside else ('2', '2')) and ('laid as far as its route reaches' in plan.group(0)) == beside,
               plan and plan.group(0) or log[-300:])
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
