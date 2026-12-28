#!/usr/bin/env python3
"""The open outline of a card edge as the plugin reads it: from the live board (build_pcb_data_from_board) as from the file.

The boards of tests/test_open_edge_of_a_card.py, loaded by KiCad's own Python: the milled edges, the holes and the outlines that come
out are the text parser's, the open path without the side nobody drew, the closed ring and the outline with a gap as they were.

Exits 77 (SKIP) only where KiCad's bundled Python cannot be found.

    python3 tests/test_open_edge_of_a_card_pcbnew.py
"""
import json
import os
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path[:0] = [TESTS, os.path.join(ROOT, 'py_router')]
from kicad_exact_fill import find_kicad_python                           # noqa: E402
import test_open_edge_of_a_card as one                                   # noqa: E402

SKIP_EXIT = 77
PROBE = r'''
import contextlib, io, json, sys
sys.path.insert(0, sys.argv[1])
import pcbnew
from kicad_parser import build_pcb_data_from_board, parse_kicad_pcb
for path in sys.argv[2:]:
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        both = [build_pcb_data_from_board(pcbnew.LoadBoard(path)), parse_kicad_pcb(path)]
    print('RESULT ' + json.dumps([[[[round(v, 4) + 0.0 for v in p] for p in ring] for ring in rings]
                                  for bi in (b.board_info for b in both)
                                  for rings in (bi.board_outlines, bi.board_cutouts, bi.board_edge_contours or [])]), flush=True)
'''


def main():
    python = find_kicad_python()
    if not python:
        print('SKIP: no KiCad Python here')
        return SKIP_EXIT
    with tempfile.TemporaryDirectory() as td:
        kinds = [('open', {}), ('closed', dict(closed=True)), ('gap', dict(gap=True))]
        boards = [one.write(os.path.join(td, name + '.kicad_pcb'), **k) for name, k in kinds]
        r = subprocess.run([python, '-c', PROBE, os.path.join(ROOT, 'py_router'), *boards], capture_output=True, text=True, timeout=170,
                           env={**os.environ, 'PYTHONDONTWRITEBYTECODE': '1'})
        rows = [json.loads(ln[7:]) for ln in r.stdout.splitlines() if ln.startswith('RESULT ')]
        one.check('every board read by both', len(rows) == len(boards), (r.stdout + r.stderr)[-800:])
        same = lambda a, b: sorted(sorted(map(tuple, ring)) for ring in a) == sorted(sorted(map(tuple, ring)) for ring in b)       # noqa: E731
        for (name, _k), row in zip(kinds, rows):
            live, text = row[:3], row[3:]
            one.check(f'{name}: outlines, holes and milled edges alike', all(same(a, b) for a, b in zip(live, text)), row)
        if rows:
            milled = [[tuple(p) for p in ring] for ring in rows[0][2]]
            # Mutation: the ring as it was closed -- a side from (26, 35) to (26, 5).
            one.check('open: each side of the milled edge a line that is drawn', len(milled) == 1 and one.drawn(
                milled[0], list(zip(one.PATH, one.PATH[1:]))), milled)
    print('FAILED ' + '; '.join(one.FAILS) if one.FAILS else 'ALL PASS')
    return 1 if one.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
