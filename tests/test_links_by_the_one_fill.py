#!/usr/bin/env python3
"""The links a board lacks are had from the one fill of its pours (board_check.links, kicad_exact_fill.refill_islands_ex).

Whoever asks which nets are open has the pours filled, and whoever asks for
the pieces of the pours too: a board is filled once for all that is asked of
it, and our own check counts the links on that fill.

  1. the links and then the pieces of the same board: one
     fill; a board changed since: another; one without pours: none; what one process of a run has filled,
     another that asks it of the same bytes has from the folder they share: not
     of another project or other rules, nor a fill that failed; and without a
     fill there are no links, but the reason
  2. a pour and two pads of its net, whole, and cut in two by a
     track of another net that does not reach its own pad: the links of each

    python3 tests/test_links_by_the_one_fill.py
"""
import os
import re
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

import kicad_exact_fill as kef                                   # noqa: E402
from board_check import links                                    # noqa: E402
from kicad_parser import shared_parses                           # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []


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


def counted(tmp):
    asked, real = [], kef.filled

    def fills(*a, **k):
        asked.append('fill')
        return real(*a, **k)

    def fails(*_a, **_k):
        asked.append('fill')
        raise RuntimeError('pour 0: the edge is open')
    try:
        kef.filled = fills
        path = board(tmp, 'asked', ((0.2, 10, 19.8, 10),))
        got, pieces = links(path), kef.refill_islands(path)
        check('1. the links, then the pieces: one fill', sorted(l[0] for l in got) == ['G', 'S'] and len(pieces['G', 'B.Cu']) == 2 and asked == ['fill'], (got, pieces, asked))
        with open(path, 'a') as f:
            f.write('\n')
        check('   the board changed since: filled anew', links(path) == got and asked == ['fill'] * 2, asked)
        with open(path) as f:
            text = f.read()
        with open(bare := os.path.join(tmp, 'bare.kicad_pcb'), 'w') as f:
            f.write(re.sub(r'\(zone\b', '(ignored', text))
        check('   a board without pours: no fill at all', sorted(l[0] for l in links(bare)) == ['G', 'S'] and asked == ['fill'] * 2, (links(bare), asked))
        with shared_parses(os.path.join(tmp, 'parses')):
            path = board(tmp, 'shared')
            first = links(path)
            for what, change, ran in (('another process of the run', None, []), ('another project', '.kicad_pro', ['fill']), ('other rules', '.kicad_dru', ['fill'])):
                if change:
                    with open(os.path.splitext(path)[0] + change, 'w') as f:
                        f.write('{}' if change == '.kicad_pro' else '(version 1)')
                kef._REFILL_MEMO.clear()                    # (as another process has it)
                del asked[:]
                check(f'   the links asked of the same bytes by {what}', (links(path), asked) == (first, ran), asked)
            kef.filled, path = fails, board(tmp, 'fails')
            for _ in range(2):
                kef._REFILL_FAILED.clear()
                why = []
                del asked[:]
                got = links(path, why=why)
            check('   a fill that failed: no links, and the reason; and it is asked for again', got is None and asked and 'could not be filled' in ' '.join(why), (got, asked, why))
    finally:
        kef.filled = real


def on_the_fill(tmp):
    for name, tracks, lacks in (('whole', (), []), ('cut', ((0.2, 10, 19.8, 10),), ['G', 'S'])):
        its = links(board(tmp, name, tracks))
        check(f'2. {name}: {len(lacks)} link(s)', sorted(l[0] for l in its) == lacks, its)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        counted(tmp)
        on_the_fill(tmp)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
