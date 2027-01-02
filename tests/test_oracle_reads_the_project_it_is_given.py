#!/usr/bin/env python3
"""A board's open links are those of its own project and rules, wherever its file lies.

The plugin's repair writes the board as it stands to a file of its own and has KiCad fill that. A `.kicad_dru` rule that
widens a pour's clearance stood beside the real board and not beside the copy, so KiCad filled the pour without it: a
pour the rule splits read whole, its link was dropped and the board left open, where the command line repaired it.

1. a copy alone in a folder: the project and the rules of the board it was written from go with it;
2. a board with files of its own keeps them;
3. other rules are another question: the fill kept for the first is not taken again.

KiCad's python is stood in for by a function that says what it was given; no KiCad is needed.

    python3 tests/test_oracle_reads_the_project_it_is_given.py
"""
import json
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

GIVEN = []      # [(the project's own mark, the rules)] of each call
BOARD = ('(kicad_pcb (version 20260206) (generator "pcbnew") (layers (0 "F.Cu" signal) (2 "B.Cu" signal))\n'
         ' (zone (net "G") (layer "F.Cu") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2) (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9)))))\n')


def python(argv, **_k):
    board = argv[2]
    read = lambda ext: open(board[:-10] + ext, encoding='utf-8').read() if os.path.isfile(board[:-10] + ext) else ''  # noqa: E731
    GIVEN.append((json.loads(read('.kicad_pro') or '{}').get('mark'), read('.kicad_dru')))
    shutil.copyfile(board, argv[3])
    return SimpleNamespace(returncode=0, stdout='REFILL_OK 0', stderr='')


def main():
    import kicad_exact_fill as kef
    from board_check import links as links_of
    fails, real = [], (kef.find_kicad_python, kef.run_child)

    def put(folder, name, **files):
        os.makedirs(folder, exist_ok=True)
        for ext, text in dict(files, kicad_pcb=BOARD).items():
            with open(os.path.join(folder, f'{name}.{ext}'), 'w', encoding='utf-8') as f:
                f.write(text)
        return os.path.join(folder, f'{name}.kicad_pcb')

    def asked(what, want, *a, **k):
        n = len(GIVEN)
        links = links_of(*a, **k)
        ok = links == [] and GIVEN[n:] == want
        print(('  ok    ' if ok else '  FAIL  ') + what + ('' if ok else f': {GIVEN[n:]}, not {want}'))
        if not ok:
            fails.append(what)
    kef.find_kicad_python, kef.run_child = (lambda: 'PYTHON'), python
    try:
        with tempfile.TemporaryDirectory() as d:
            real_board = put(os.path.join(d, 'real'), 'b', kicad_pro='{"mark": "real"}', kicad_dru='(version 1) wide')
            copy = put(os.path.join(d, 'copy'), 'c')
            asked('the copy alone: no project, no rules', [(None, '')], copy)
            asked('the copy with the board it was written from', [('real', '(version 1) wide')], copy, project_from=real_board)
            asked('the same again: the answer is kept', [], copy, project_from=real_board)
            put(os.path.join(d, 'real'), 'b', kicad_dru='(version 1) wider')
            asked('other rules: asked anew', [('real', '(version 1) wider')], copy, project_from=real_board)
            own = put(os.path.join(d, 'own'), 'o', kicad_pro='{"mark": "own"}', kicad_dru='(version 1) own')
            asked('a board with files of its own', [('own', '(version 1) own')], own, project_from=real_board)
    finally:
        kef.find_kicad_python, kef.run_child = real
    if fails:
        print(f'{len(fails)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
