#!/usr/bin/env python3
"""KiCad's own fill of the pours without a Python that has pcbnew (kicad_exact_fill).

KiCad 11 bundles no Python with pcbnew, and the exact fill came from there: on a
machine with KiCad 11 alone every step read the pours off our model of them, and
a pour KiCad has in two pieces was seen open and could not be joined. kicad-cli
refills the pours and saves the board (`pcb drc --refill-zones --save-board`,
KiCad 10 and later), so the pieces come from it where there is no pcbnew.

  1. which of the two is asked, on a scripted KiCad: pcbnew where there is one;
     else kicad-cli, on a copy without the stored fills, with the board's rules
     and only the check for open links on; its answer and its failure are kept;
     with neither, a reason that says so; and with KiCad 10 and 11 side by side
     kicad-cli for a board the pcbnew cannot load, the format remembered
  2. with kicad-cli: a via of another net under a fill stored before it was
     drilled: the pour is pulled back from it
  3. with pcbnew too: the same polygons from both, on that board and on one of
     the repo's with four pieces
  4. the filled board to deliver (write_filled_board) from kicad-cli: the same
     fill, the same vias with the same protection and the record the routing
     steps left on the board, as from pcbnew

    python3 tests/test_exact_fill_by_kicad_cli.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

import kicad_exact_fill as kef                                   # noqa: E402
import kicad_oracle                                              # noqa: E402
import tool_records                                              # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []
G = ('G', 'B.Cu')
STORED = ('\t\t(filled_polygon (layer "B.Cu") (pts ' + ' '.join(f'(xy {x} {y})' for x, y in FULL) + '))\n')


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def board(tmp):
    """a pour of G on the back with a fill stored over a via of S that does not reach its pad yet"""
    path = os.path.join(tmp, 'b.kicad_pcb')
    write_board(path, [('J1', 3, 3, 'G', 'th', 1.6, 1.6), ('J2', 16, 16, 'G', 'th', 1.6, 1.6), ('V', 10, 6, 'S', 'F.Cu', .5, .5)],
                [('G', 'B.Cu', FULL)], [])
    with open(path) as f:
        head, tail = f.read().split('\t\t(polygon ', 1)
    line, rest = tail.split('\n', 1)
    via = '\t(via (at 10 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000001"))\n)\n'
    with open(path, 'w') as f:
        f.write(head + '\t\t(polygon ' + line + '\n' + STORED + rest.rstrip()[:-1] + via)
    with open(os.path.join(tmp, 'b.kicad_pro'), 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.17}, 'rule_severities': {'clearance': 'error'}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.22}]}}, f)
    return path


def scripted(tmp):
    path, asked = board(tmp), []
    poured = STORED.replace('(xy 0.5 0.5)', '(xy 1.5 1.5)')

    def child(argv, **_k):
        staged = argv[-1]
        with open(staged, encoding='utf-8') as f:
            text = f.read()
        with open(os.path.splitext(staged)[0] + '.kicad_pro', encoding='utf-8') as f:
            asked.append((argv, text, json.load(f)))
        if ok[0]:
            with open(staged, 'w', encoding='utf-8') as f:
                f.write(text.replace('\t\t(polygon ', poured + '\t\t(polygon '))
        return subprocess.CompletedProcess(argv, 0 if ok[0] else 3, '', '' if ok[0] else 'Failed to load board')
    was = kef.find_kicad_python, kicad_oracle.find_kicad_cli, kef.run_child, kicad_oracle.run_child
    ok = [True]

    def runs(f):
        kef.run_child = kicad_oracle.run_child = f
    try:
        kef.find_kicad_python = lambda: None
        runs(child)
        kicad_oracle.find_kicad_cli = lambda warn=True: None
        isl, st = kef.refill_islands_ex(path)
        check('1. neither pcbnew nor kicad-cli: no fill, and why', isl is None and st.reason == 'no_kicad_python' and 'no kicad-cli' in st.why(), st)
        kicad_oracle.find_kicad_cli = lambda warn=True: 'KICAD-CLI'
        isl, st = kef.refill_islands_ex(path)
        argv, text, proj = asked[0] if asked else ([], '', {})
        check('   no pcbnew: kicad-cli refills and saves a copy of the board',
              st.ok and argv[:3] == ['KICAD-CLI', 'pcb', 'drc'] and {'--refill-zones', '--save-board'} <= set(argv) and argv[-1] != path, (st, argv))
        with open(path) as f:
            given = f.read()
        check('   the copy has the board without its stored fill', text == given.replace(STORED.strip('\t\n'), '') != given, text[-900:])
        ds = proj.get('board', {}).get('design_settings', {})
        check('   its rules and classes, and only the check for open links on',
              ds.get('rules') == {'min_clearance': 0.17} and proj['net_settings']['classes'][0]['clearance'] == 0.22
              and ds['rule_severities']['clearance'] == 'ignore' and ds['rule_severities']['unconnected_items'] == 'error', ds)
        check('   the pieces are those of the saved copy', isl == {G: [[(1.5, 1.5), *FULL[1:]]]}, isl)
        again, st = kef.refill_islands_ex(path)
        check('   asked again: the same without a run', again == isl and st.ok and len(asked) == 1, (st, len(asked)))
        with open(path, 'a') as f:
            f.write('\n')
        ok[0] = False
        got = [kef.refill_islands_ex(path) for _ in range(2)]
        check('   a kicad-cli that cannot: no fill, its words, and it is not asked twice',
              [i for i, _s in got] == [None, None] and got[0][1].reason == 'refill_failed' and 'Failed to load' in got[0][1].why()
              and got[1][1].reason == 'memoised_failure' and len(asked) == 2, got)
        kef.find_kicad_python = lambda: 'PYTHON'
        with open(path, 'a') as f:
            f.write('\n')
        del asked[:]
        runs(lambda argv, **_k: asked.append((argv,)) or subprocess.CompletedProcess(argv, 4, '', 'died while it filled'))
        got = kef.refill_islands_ex(path)[1]
        check('   where a python has pcbnew it alone is asked', [a[0][0] for a in asked] == ['PYTHON'] and 'died' in got.why(), (asked, got))
        del asked[:]
        ok[0] = True
        runs(lambda argv, **_k: child(argv) if argv[0] == 'KICAD-CLI' else (
            asked.append((argv,)) or subprocess.CompletedProcess(argv, 3, 'REFILL_FAIL LoadBoard returned None', '')))
        for _ in range(2):
            with open(path, 'a') as f:
                f.write('\n')
            isl, st = kef.refill_islands_ex(path)
        check('   a board it cannot load: kicad-cli fills it, and is asked at once for the next one in that format',
              st.ok and isl == {G: [[(1.5, 1.5), *FULL[1:]]]} and [a[0][0] for a in asked] == ['PYTHON', 'KICAD-CLI', 'KICAD-CLI'],
              (st, [a[0][0] for a in asked]))
    finally:
        kef.find_kicad_python, kicad_oracle.find_kicad_cli, kef.run_child, kicad_oracle.run_child = was
        kef._LATER_FORMATS.clear()


def with_kicad(tmp):
    cli, python = kicad_oracle.find_kicad_cli(warn=False), kef.find_kicad_python()
    version = kicad_oracle.kicad_cli_version(cli) if cli else None
    if not version or int(version.split('.')[0]) < 10:
        print(f'2, 3. not run: no kicad-cli of KiCad 10 or later here ({version})')
        return
    was = kef.find_kicad_python
    shape = lambda isl: {k: sorted(tuple(sorted({(round(x, 3), round(y, 3)) for x, y in p})) for p in v) for k, v in (isl or {}).items()}   # noqa: E731
    sonde = os.path.join(tmp, 'sonde.kicad_pcb')
    shutil.copyfile(os.path.join(ROOT, 'kicad_files', 'sonde_u.kicad_pcb'), sonde)
    for n, path, pieces in ((2, board(tmp), 1), (3, sonde, 4)):
        try:
            kef.find_kicad_python = lambda: None
            ours, st = kef.refill_islands_ex(path)
        finally:
            kef.find_kicad_python = was
        got = sum(map(len, (ours or {}).values()))
        check(f'{n}. kicad-cli {version}: {pieces} piece(s)', st.ok and got == pieces, (st, got))
        if n == 2:
            check('   none of it over the via drilled after the fill was stored',
                  not any(kef.point_in_poly(10.1, 10.1, p) for p in (ours or {}).get(G, [])), ours)
        if python:
            kef._REFILL_MEMO.clear()
            theirs, st = kef.refill_islands_ex(path)
            if int(version.split('.')[0]) == 10:
                check('   the polygons pcbnew gives', st.ok and shape(ours) == shape(theirs), (st, shape(ours), shape(theirs)))

    record = {'protected_nets': ['S'], 'records_rev': 1}
    path = board(tmp)
    # (and a via of S in its pad on the front: under solder, so the delivery declares it filled and capped)
    with open(path) as f:
        text = f.read().rstrip()[:-1]
    with open(path, 'w') as f:
        f.write(text + '\t(via (at 10 6) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000002"))\n)\n')
    tool_records.write_board_namespace(path, record)

    def delivered(name):
        out = os.path.join(tmp, name)
        st = kef.write_filled_board(path, out)
        pcb = parse_kicad_pcb(out) if st.ok else None
        with open(out if st.ok else os.devnull, encoding='utf-8') as f:
            islands = kef.parse_filled_islands(f.read())
        return st, islands, pcb and sorted((v.x, v.y, v.size, pcb.nets[v.net_id].name, sorted((v.tenting_attrs or {}).items())) for v in pcb.vias), \
            st.ok and tool_records.board_namespace(out)
    try:
        kef.find_kicad_python = lambda: None
        st, fill, vias, kept = delivered('cli.kicad_pcb')
    finally:
        kef.find_kicad_python = was
    check(f'4. the board to deliver from kicad-cli {version}: filled, with its two vias', st.ok and fill.get(G) and len(vias) == 2, (st, vias))
    check('   the one in the pad declared filled and capped, the other left to the board',
          bool(vias) and [sorted(k for k, _v in v[4]) for v in vias] == [['capping', 'filling'], []], vias)
    check('   and the record on it', kept == record, kept)
    if python and int(version.split('.')[0]) == 10:
        st, fill2, vias2, kept2 = delivered('pcbnew.kicad_pcb')
        check('   as from pcbnew', st.ok and (shape(fill), vias, kept) == (shape(fill2), vias2, kept2), (st, vias2, kept2))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        scripted(tmp)
        with_kicad(tmp)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
