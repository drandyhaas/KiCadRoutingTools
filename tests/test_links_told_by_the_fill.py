#!/usr/bin/env python3
"""Where KiCad has filled a board's pours and found no link missing, it is not
asked for the list of them (kicad_exact_fill.links_left, kicad_oracle.kicad_unconnected).

The process that fills the pours counts the links left in a hundredth of a
second. The list of them comes from KiCad's check, in a process of its own that
loads the board, fills the pours again the same way and, beside one pour among
hundreds of keep-outs, takes twenty times as long as the fill. At the end of
nearly every step there is nothing on the list.

  1. on a scripted KiCad: none left as the pours were filled: an empty list and
     no check; some left, none told, a board changed since, or a second look
     asked for (`again`): the check runs; a caller that has had nothing filled
     (`count_first`) asks the fill first, where a python has pcbnew; and what one
     process of a run has filled, another that asks it of the same bytes has from
     the folder they share, pieces and count: not of another project, nor a fill
     that failed
  2. with KiCad: a pour and two pads of its net, whole, and cut in two by a
     track of another net that does not reach its own pad: the count is the
     length of the check's list, from pcbnew and out of kicad-cli's report, and
     the pieces of the pour are those of a fill that counted nothing

    python3 tests/test_links_told_by_the_fill.py
"""
import json
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

import kicad_exact_fill as kef                                   # noqa: E402
import kicad_oracle                                              # noqa: E402
from kicad_parser import shared_parses                           # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []
LINK = {'items': [{'description': f'Pad {n} [G] of J{n} on B.Cu', 'pos': {'x': 3.0 * n, 'y': 3.0}} for n in (1, 2)]}


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def board(tmp, name, tracks=()):
    path = os.path.join(tmp, name + '.kicad_pcb')
    write_board(path, [('J1', 3, 3, 'G', 'th', 1.6, 1.6), ('J2', 16, 16, 'G', 'th', 1.6, 1.6), ('V', 10, 6, 'S', 'F.Cu', .5, .5)],
                [('G', 'B.Cu', FULL)], [])
    if tracks:
        with open(path) as f:
            text = f.read().rstrip()[:-1]
        with open(path, 'w') as f:
            f.write(text + ''.join(f'\t(segment (start {a} {b}) (end {c} {d}) (width 0.3) (layer "B.Cu") (net 2) '
                                   f'(uuid "00000000-0000-0000-0000-0000000000{n:02d}"))\n' for n, (a, b, c, d) in enumerate(tracks)) + ')\n')
    return path


def scripted(tmp):
    told, asked = ['LINKS 0'], []

    def child(argv, **_k):
        asked.append('fill' if argv[0] == 'PYTHON' else 'check')
        if argv[0] == 'PYTHON':
            with open(argv[2], encoding='utf-8') as f, open(argv[3], 'w', encoding='utf-8') as g:
                g.write(f.read())
            return subprocess.CompletedProcess(argv, 0, 'REFILL_OK 1\n' + told[0], '')
        with open(argv[argv.index('-o') + 1], 'w') as f:
            json.dump({'violations': [], 'unconnected_items': [LINK]}, f)
        return subprocess.CompletedProcess(argv, 5, '', '')
    was = kef.find_kicad_python, kef.run_child, kicad_oracle.run_child
    try:
        kef.find_kicad_python, kef.run_child, kicad_oracle.run_child = (lambda: 'PYTHON'), child, child
        for n, (what, says, before, how, want, ran) in enumerate((
                ('filled, none left: an empty list, and no check runs', 'LINKS 0', True, {}, 0, ['fill']),
                ('some left: the check lists them', 'LINKS 3', True, {}, 1, ['fill', 'check']),
                ('not told: the check says', '', True, {}, 1, ['fill', 'check']),
                ('not filled yet: the check says, and nothing is filled for it', 'LINKS 0', False, {}, 1, ['check']),
                ('a second look asked for: the check looks', 'LINKS 0', True, {'again': True}, 1, ['fill', 'check']),
                ('the count asked for first, none left: no check', 'LINKS 0', False, {'count_first': True}, 0, ['fill']),
                ('the count asked for first, some left: the check lists them', 'LINKS 1', False, {'count_first': True}, 1, ['fill', 'check']))):
            path, told[0] = board(tmp, f's{n}'), says
            del asked[:]
            if before:
                kef.refill_islands(path)
            got = kicad_oracle.kicad_unconnected(path, 'CLI', **how)
            check('1. ' + what, got is not None and len(got) == want and asked == ran, (got, asked))
        path, told[0] = board(tmp, 'changed'), 'LINKS 0'
        kef.refill_islands(path)
        with open(path, 'a') as f:
            f.write('\n')
        del asked[:]
        check('   the board changed since it was filled: the check runs',
              len(kicad_oracle.kicad_unconnected(path, 'CLI') or ()) == 1 and asked == ['check'], asked)
        with shared_parses(os.path.join(tmp, 'parses')):
            told[0] = 'LINKS 2'
            first = kef.refill_islands(path)
            for what, change, ran in (('another process of the run', None, []), ('another project', '.kicad_pro', ['fill']), ('other rules', '.kicad_dru', ['fill'])):
                if change:
                    with open(os.path.splitext(path)[0] + change, 'w') as f:
                        f.write('{}' if change == '.kicad_pro' else '(version 1)')
                kef._REFILL_MEMO.clear()                    # (as another process has it)
                del asked[:]
                check(f'   the fill asked of the same bytes by {what}', (kef.refill_islands(path), kef.links_left(path), asked) == (first, 2, ran), asked)
            kef.run_child = lambda argv, **_k: (asked.append('fill'), subprocess.CompletedProcess(argv, 1, 'REFILL_FAIL', ''))[1]
            path = board(tmp, 'fails')
            for _ in range(2):
                kef._REFILL_FAILED.clear()
                del asked[:]
                kef.refill_islands(path)
            check('   one that failed is asked again', asked and asked[0] == 'fill', asked)
            kef.run_child = child
        kef.find_kicad_python = lambda: None
        del asked[:]
        got = kicad_oracle.kicad_unconnected(board(tmp, 'nopy'), 'CLI', count_first=True)
        check('   no python with pcbnew: the check alone, which fills by itself', len(got or ()) == 1 and asked == ['check'], asked)
    finally:
        kef.find_kicad_python, kef.run_child, kicad_oracle.run_child = was


def with_kicad(tmp):
    cli, python = kicad_oracle.find_kicad_cli(warn=False), kef.find_kicad_python()
    if not (cli and python):
        print('2. not run: no KiCad with pcbnew here')
        return
    nameless = kicad_oracle.kicad_cli_version(cli) == '9.0.0'
    for name, tracks, left in (('whole', (), 0), ('cut', ((0.2, 10, 19.8, 10),), 2)):
        path = board(tmp, name, tracks)
        islands, told = kef.refill_islands(path), kef.links_left(path)
        listed = kicad_oracle.kicad_unconnected(path, cli, again=True)
        # (KiCad 9.0.0's report names no pad's net: some are open, and it is no list)
        check(f'2. {name}: {left} counted by pcbnew, {left} listed by the check',
              told == left and (left > 0 and nameless if listed is None else len(listed) == left), (told, listed))
        was, script = kef.find_kicad_python, kef._REFILL_SCRIPT
        try:
            kef._REFILL_MEMO.clear()
            kef._REFILL_SCRIPT = script[:script.index('# How many links')]
            check('   the pieces of the pours are those of a fill that counted nothing',
                  kef.refill_islands(path) == islands and kef.links_left(path) is None, kef.links_left(path))
            if int((kicad_oracle.kicad_cli_version(cli) or '0').split('.')[0]) >= 10:
                kef._REFILL_MEMO.clear()
                kef.find_kicad_python = lambda: None
                kef.refill_islands(path)
                check('   and kicad-cli, asked to fill them, reports as many', kef.links_left(path) == left, kef.links_left(path))
        finally:
            kef.find_kicad_python, kef._REFILL_SCRIPT = was, script
            kef._REFILL_MEMO.clear()


def main():
    with tempfile.TemporaryDirectory() as tmp:
        scripted(tmp)
        with_kicad(tmp)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
