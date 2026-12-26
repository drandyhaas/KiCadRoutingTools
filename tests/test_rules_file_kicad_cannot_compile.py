#!/usr/bin/env python3
"""A board whose .kicad_dru KiCad 11 cannot compile keeps KiCad's answers.

KiCad 10 drops such a file in silence and checks the board without it. kicad-cli
11 stops instead ("DRC incomplete: could not compile custom design rules", exit
3, no report). The steps that ask it for the open links and for the pours' fill
then had no answer, and whether KiCad loads the file could not be said either.
The open KiCad 11 fills such a board as one without a rules file, so our copy
goes once more without it.

  1. on a scripted KiCad: the open links and the fill come from a second run
     without the staged rules file; the board's own file stays; another failure
     is not asked twice; whether the file loads: no, with KiCad's own reason
  2. with KiCad 11: the same on a real board

    python3 tests/test_rules_file_kicad_cannot_compile.py
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

import dru_load                                                  # noqa: E402
import kicad_exact_fill as kef                                   # noqa: E402
import kicad_oracle                                              # noqa: E402
from test_exact_fill_by_kicad_cli import board, G                # noqa: E402

FAILS = []
BROKEN = '(version 1)\n(rule "a" (layer "NOPE") (constraint clearance (min 0.3mm)))\n'
SAYS = "DRC incomplete: could not compile custom design rules.\nERROR: Unrecognized layer 'NOPE'. in '{}', line 3, offset 19.\n"
LINK = {'items': [{'description': 'PTH pad 1 [G] of J1', 'pos': {'x': 3, 'y': 3}}, {'description': 'PTH pad 1 [G] of J2', 'pos': {'x': 16, 'y': 16}}]}


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def answers(path, cli):
    """(open links, pieces of the pour) from CLI, without pcbnew, nothing remembered"""
    was = kef.find_kicad_python, kicad_oracle.find_kicad_cli
    kicad_oracle._UNCONNECTED_MEMO.clear(), kef._REFILL_MEMO.clear(), kef._REFILL_FAILED.clear()
    try:
        kef.find_kicad_python, kicad_oracle.find_kicad_cli = (lambda: None), (lambda warn=True: cli)
        with contextlib.redirect_stdout(io.StringIO()):
            return kicad_oracle.kicad_unconnected(path, cli), kef.refill_islands(path)
    finally:
        kef.find_kicad_python, kicad_oracle.find_kicad_cli = was


def scripted(tmp):
    path, rules, asked, why = board(tmp), os.path.join(tmp, 'b.kicad_dru'), [], [SAYS]
    with open(rules, 'w') as f:
        f.write(BROKEN)

    def child(argv, **_k):
        staged = next(a for a in argv if a.endswith('.kicad_pcb'))
        beside = os.path.splitext(staged)[0] + '.kicad_dru'
        asked.append(os.path.isfile(beside))
        if asked[-1]:
            return subprocess.CompletedProcess(argv, 3, '', why[0].format(beside))
        with open(argv[argv.index('-o') + 1], 'w') as f:
            json.dump({'unconnected_items': [LINK]}, f)
        if '--save-board' in argv:
            with open(staged) as f:
                text = f.read()
            with open(staged, 'w') as f:
                f.write(text.replace('\t\t(polygon ', '\t\t(filled_polygon (layer "B.Cu") (pts (xy 1 1) (xy 9 1) (xy 9 9)))\n\t\t(polygon '))
        return subprocess.CompletedProcess(argv, 0, '', '')
    was = kicad_oracle.run_child
    try:
        kicad_oracle.run_child = child
        links, fill = answers(path, 'KICAD-CLI')
        check('1. each asked twice, the second time without the rules file', asked == [True, False] * 2, asked)
        check('   the open links are read', links and links[0][0] == 'G', links)
        check('   and the fill', fill == {G: [[(1.0, 1.0), (9.0, 1.0), (9.0, 9.0)]]}, fill)
        with open(rules) as f:
            check("   the board's own rules file is as it was", f.read() == BROKEN)
        del asked[:]
        why[0] = 'Failed to load board'
        check('   another failure is one', answers(path, 'KICAD-CLI') == (None, None) and asked == [True, True], asked)
    finally:
        kicad_oracle.run_child = was

    was = dru_load.subprocess.run, dru_load._find_cli, dru_load.cli_version, os.environ.get('XDG_CACHE_HOME')
    os.environ['XDG_CACHE_HOME'] = os.path.join(tmp, 'cache')
    try:
        dru_load._find_cli, dru_load.cli_version = (lambda: 'KICAD-CLI'), (lambda cli: '11.0.0')
        for said, want in ((SAYS, {'loaded': False, 'said': "Unrecognized layer 'NOPE' (line 3)"}),
                           ("DRC incomplete: could not compile custom design rules.\nParse error in 'a', line 0, offset 0.\n",
                            {'loaded': False, 'said': "Parse error in 'a'"}),
                           ('Failed to load board', {'loaded': None})):
            dru_load._MEMO.clear()
            shutil.rmtree(os.environ['XDG_CACHE_HOME'], ignore_errors=True)
            dru_load.subprocess = type('S', (), {'run': staticmethod(lambda argv, **_k: subprocess.CompletedProcess(
                argv, 3, '', said.format(argv[-1][:-10] + '.kicad_dru'))), 'TimeoutExpired': subprocess.TimeoutExpired})
            got = dru_load.kicad_loads_dru(BROKEN)
            check(f'   does KiCad load the file: {want}', {k: got.get(k) for k in want} == want, got)
        dru_load._MEMO.clear()
        shutil.rmtree(os.environ['XDG_CACHE_HOME'], ignore_errors=True)
        dru_load.subprocess.run = staticmethod(lambda argv, **_k: subprocess.CompletedProcess(argv, 3, '', SAYS.format(argv[-1][:-10] + '.kicad_dru')))
        rows = dru_load.refusals(BROKEN, [])
        check("   the step says it in KiCad's words", len(rows) == 1 and "cannot compile it: Unrecognized layer 'NOPE'" in rows[0]['reason'], rows)
    finally:
        dru_load.subprocess, dru_load._find_cli, dru_load.cli_version = subprocess, was[1], was[2]
        os.environ.pop('XDG_CACHE_HOME') if was[3] is None else os.environ.__setitem__('XDG_CACHE_HOME', was[3])
        dru_load._MEMO.clear()


def with_kicad(tmp):
    cli = kicad_oracle.find_kicad_cli(warn=False)
    version = kicad_oracle.kicad_cli_version(cli) if cli else None
    if not version or int(version.split('.')[0]) < 11:
        print(f'2. not run: no kicad-cli of KiCad 11 or later here ({version})')
        return
    path, rules = board(tmp), os.path.join(tmp, 'b.kicad_dru')
    os.path.exists(rules) and os.unlink(rules)
    without = answers(path, cli)
    with open(rules, 'w') as f:
        f.write(BROKEN)
    got = answers(path, cli)
    check(f'2. kicad-cli {version}: links and fill as without a rules file', got == without and got[1] and got[0] is not None, (got, without))
    said = dru_load.kicad_loads_dru(BROKEN, path)
    check('   and it says that it does not load it', said['loaded'] is False and 'NOPE' in said.get('said', ''), said)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        scripted(tmp)
        with_kicad(tmp)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
