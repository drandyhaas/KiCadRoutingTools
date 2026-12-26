#!/usr/bin/env python3
"""The chain after the bus step draws at the sizes of the board the bus step was given (awx/chain_after_bus.py).

  python3 tests/test_622_chain_sizes_before_bus.py

A bus step lowers its project's minimums to the smallest via it drew, so its copper is graded at its own sizes. The chain
read its via off that board, and a few fine vias in pads became the size of every via after them. Autoroute with a bus
step of its own reads its input once, before that step. The plan (--dry-run) of a small board, its minimums a via of
0.5 / 0.3, and of the same board as a bus step hands it on, its minimums lowered to 0.25 / 0.15:

1. the chain's via and drill are the first board's, and the log says what the second would have given;
2. its other sizes too, each as autoroute reads it off the first board;
3. the bus step's board keeps its lowered minimums: its copper is graded at them;
4. sizes given (--sizes) are the chain's, as before.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIXTURE = os.path.join(ROOT, 'kicad_files', 'qfn_diffpair_escape.kicad_pcb')
SIZES = ('clearance', 'track', 'via', 'drill', 'fine_via', 'fine_drill', 'pair_gap', 'pair_width', 'size_rungs')
MINIMA = dict(min_via_diameter=0.5, min_through_hole_diameter=0.3, min_via_annular_width=0.1)
LOWERED = dict(min_via_diameter=0.25, min_through_hole_diameter=0.15, min_via_annular_width=0.05)


def staged(d, name, rules):
    """the board as `d`/`name`, its project's minimums `rules`"""
    b = os.path.join(d, name + '.kicad_pcb')
    shutil.copyfile(FIXTURE, b)
    with open(os.path.join(d, name + '.kicad_pro'), 'w') as f:
        json.dump({'board': {'design_settings': {'rules': rules}}}, f)
    return b


def analysis(*argv):
    """(the analysis a dry run prints, its whole output)"""
    r = subprocess.run([sys.executable, '-X', 'utf8', *argv, '--dry-run'], capture_output=True, text=True)
    got = [ln for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE_ANALYSIS: ')]
    if len(got) != 1:
        raise SystemExit(f'BROKEN TEST: no plan from {argv[0]}: exit {r.returncode}\n{r.stdout[-1500:]}\n{r.stderr[-1500:]}')
    return json.loads(got[0].split(': ', 1)[1]), r.stdout


BAD, N = [], [0]


def check(what, got, want):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f' -- got {got}, not {want}'))


with tempfile.TemporaryDirectory() as td:
    pre, bus = staged(td, 'input', MINIMA), staged(td, 'bus', LOWERED)
    os.makedirs(os.path.join(td, 'bus.bus'))
    with open(os.path.join(td, 'bus.bus', 'summary.json'), 'w') as f:
        json.dump({'buses': []}, f)
    chain = [os.path.join(ROOT, 'awx', 'chain_after_bus.py'), pre, bus, os.path.join(td, 'out.kicad_pcb')]
    own, _ = analysis(os.path.join(ROOT, 'py_router', 'autoroute.py'), pre, os.path.join(td, 'own.kicad_pcb'))
    a, said = analysis(*chain)
    check('1. the via and drill of the board before the bus step', (a['via'], a['drill']), (0.5, 0.3))
    check('1. ...and the log says what the bus step\'s board would have given', 'what it drew: via 0.45, drill 0.2\n' in said, True)
    check('2. every size as autoroute reads it off that board', {k: a[k] for k in SIZES}, {k: own[k] for k in SIZES})
    with open(bus[:-len('.kicad_pcb')] + '.kicad_pro') as f:
        check('3. the bus step\'s board keeps its lowered minimums', json.load(f)['board']['design_settings']['rules'], LOWERED)
    a, _ = analysis(*chain, '--sizes', '0.1,0.1,0.6,0.35')
    check('4. sizes given are the chain\'s', (a['via'], a['drill']), (0.6, 0.35))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
