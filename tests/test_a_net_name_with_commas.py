#!/usr/bin/env python3
"""A net whose name has commas in it is a net to the pair step, not a list of patterns.

  python3 tests/test_a_net_name_with_commas.py

--nets takes several patterns in one word, "A_P,A_N" (#143), and cut every word at its commas. A sheet may be called "Fan, LED",
and with it each of its nets: the pair of such a sheet matched nothing, and the autorouter went on without the pair step.

1. a pair on such a sheet, named net by net as the autorouter names it, is laid;
2. two patterns in one word are still two;
3. a word that names no net at all, commas or none, is told, and ends the step.
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import evidence, tool                                     # noqa: E402
from synth import RoutingBoard                                           # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def lay(td, name, sheet, *nets):
    """(exit code, what the pair step says, {net: how many tracks it laid}) of a pair on a SHEET, asked for by the words NETS"""
    b = RoutingBoard(40, 20, layers=('F.Cu', 'B.Cu'))
    for ref, x in (('J1', 6), ('J2', 34)):
        for k, leg in enumerate('PN'):
            b.pad(f'{ref}{leg}', x, 9.75 + 0.5 * k, f'{sheet}OUT_{leg}', sx=0.3, sy=0.3)
    src, dst = os.path.join(td, name + '.kicad_pcb'), os.path.join(td, name + '_out.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route_diff.py'), src, dst, '--nets', *nets, '--track-width', '0.15', '--diff-pair-gap', '0.2', '--clearance', '0.15'],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    if 'Traceback' in r.stderr:
        raise AssertionError('BROKEN TEST: route_diff.py\n' + r.stderr[-1500:])
    laid = {}
    if os.path.exists(dst):
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(evidence(dst, name))
        for s in pcb.segments:
            laid[pcb.nets[s.net_id].name] = laid.get(pcb.nets[s.net_id].name, 0) + 1
    return r.returncode, r.stdout, laid


with tempfile.TemporaryDirectory(prefix='commas_') as td_:
    S = '/Fan controller, AC, standby LED/'
    code, text, laid = lay(td_, 'sheet', S, S + 'OUT_P', S + 'OUT_N')
    check('1. a pair on a sheet with commas in its name is laid', code == 0 and set(laid) == {S + 'OUT_P', S + 'OUT_N'} and 'matched no net' not in text, f'{code} {laid} {text[-400:]}')
    code, text, laid = lay(td_, 'two', '/A/', '/A/OUT_P,/A/OUT_N')
    check('2. two patterns in one word are two', code == 0 and set(laid) == {'/A/OUT_P', '/A/OUT_N'}, f'{code} {laid}')
    code, text, laid = lay(td_, 'none', '/A/', '/B, C/OUT_P')
    check('3. a word that names no net is told and ends the step', code == 2 and not laid and re.search(r"net pattern '/B' matched no net", text), f'{code} {text[-300:]}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
