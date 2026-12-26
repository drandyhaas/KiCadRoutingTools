#!/usr/bin/env python3
"""KiCad is asked for a board's open links by the board's own project and rules, wherever its file lies.

The plugin's repair writes the board as it stands to a file of its own and has KiCad check that. A `.kicad_dru` rule that
widens a pour's clearance stood beside the real board and not beside the copy, so KiCad filled the pour without it: a
pour the rule splits read whole, its link was dropped and the board left open, where the command line repaired it.

1. a copy alone in a folder: the project and the rules of the board it was written from go with it;
2. a board with files of its own keeps them;
3. other rules are another question: the answer kept for the first is not given again.

kicad-cli is stood in for by a function that says what it was given; no KiCad is needed.

    python3 tests/test_oracle_reads_the_project_it_is_given.py
"""
import json
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

GIVEN = []      # [(the project's own mark, the rules)] of each call


def cli(argv, **_k):
    board = next(a for a in argv if a.endswith('.kicad_pcb'))
    read = lambda ext: open(board[:-10] + ext, encoding='utf-8').read() if os.path.isfile(board[:-10] + ext) else ''  # noqa: E731
    GIVEN.append((json.loads(read('.kicad_pro') or '{}').get('mark'), read('.kicad_dru')))
    with open(argv[argv.index('-o') + 1], 'w', encoding='utf-8') as f:
        json.dump({'unconnected_items': []}, f)
    return SimpleNamespace(returncode=0, stdout='', stderr='')


def main():
    import kicad_oracle as ko
    fails, real = [], subprocess.run

    def put(folder, name, **files):
        os.makedirs(folder, exist_ok=True)
        for ext, text in dict(files, kicad_pcb='(kicad_pcb (version 20260206) (generator "pcbnew"))').items():
            with open(os.path.join(folder, f'{name}.{ext}'), 'w', encoding='utf-8') as f:
                f.write(text)
        return os.path.join(folder, f'{name}.kicad_pcb')

    def asked(what, want, *a, **k):
        n = len(GIVEN)
        links = ko.kicad_unconnected(*a, **k)
        ok = links == [] and GIVEN[n:] == want
        print(('  ok    ' if ok else '  FAIL  ') + what + ('' if ok else f': {GIVEN[n:]}, not {want}'))
        if not ok:
            fails.append(what)
    subprocess.run = cli
    try:
        with tempfile.TemporaryDirectory() as d:
            real_board = put(os.path.join(d, 'real'), 'b', kicad_pro='{"mark": "real"}', kicad_dru='(version 1) wide')
            copy = put(os.path.join(d, 'copy'), 'c')
            asked('the copy alone: no project, no rules', [(None, '')], copy, 'kicad-cli')
            asked('the copy with the board it was written from', [('real', '(version 1) wide')], copy, 'kicad-cli', project_from=real_board)
            asked('the same again: the answer is kept', [], copy, 'kicad-cli', project_from=real_board)
            put(os.path.join(d, 'real'), 'b', kicad_dru='(version 1) wider')
            asked('other rules: asked anew', [('real', '(version 1) wider')], copy, 'kicad-cli', project_from=real_board)
            own = put(os.path.join(d, 'own'), 'o', kicad_pro='{"mark": "own"}', kicad_dru='(version 1) own')
            asked('a board with files of its own', [('own', '(version 1) own')], own, 'kicad-cli', project_from=real_board)
    finally:
        subprocess.run = real
    if fails:
        print(f'{len(fails)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
