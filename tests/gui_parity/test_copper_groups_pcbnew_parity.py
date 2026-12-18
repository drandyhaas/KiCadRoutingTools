#!/usr/bin/env python3
"""A track's and a via's KiCad groups: the text parser against pcbnew.

`PCBData.copper_groups` (kicad_parser.extract_copper_groups) is what a rule's
memberOfGroup() reads of a track or a via. Both parse paths fill it from the
board file's text -- the pcbnew path re-reads the file, as it does for a
part's groups -- so this gate asks pcbnew itself: every track's and via's
groups, its parent group and each enclosing one up the chain, must be the
names the text parser read for its uuid, on a board with nested groups in
both file dialects; and `build_pcb_data_from_board` must carry the same map.

Needs pcbnew; re-execs into KiCad's python automatically. Does not
self-skip: a gate that exits 0 without running reports what it guards as
checked.

    python3 tests/gui_parity/test_copper_groups_pcbnew_parity.py
"""
import glob
import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'tests'))

from kicad_locate import path_version_key  # noqa: E402
KICAD_PYTHONS = [
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/"
    "Versions/Current/bin/python3",
    "/usr/bin/python3",
    os.path.expandvars(r"C:\Program Files\KiCad\bin\python.exe"),
    *sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\python.exe"),
            key=path_version_key, reverse=True),
]


def _reexec_into_kicad():
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        r = subprocess.run([cand, '-c', 'import pcbnew'], capture_output=True)
        if r.returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode)
    print("ERROR: no python with pcbnew found; this gate does not self-skip")
    sys.exit(2)


def pcbnew_groups(board):
    """{uuid: names} of every track and via of a pcbnew board, read off pcbnew's own group model"""
    out = {}
    for t in board.GetTracks():
        names, g = set(), t.GetParentGroup()
        while g is not None:
            names.add(g.GetName())
            # (KiCad 10 hands back an EDA_GROUP; its board item is the PCB_GROUP that has a parent)
            item = g.AsEdaItem() if hasattr(g, 'AsEdaItem') else g
            g = item.GetParentGroup() if hasattr(item, 'GetParentGroup') else None
        if names:
            out[t.m_Uuid.AsString().lower()] = frozenset(names)
    return out


def run():
    import pcbnew
    from kicad_parser import parse_kicad_pcb, build_pcb_data_from_board
    from test_copper_group_rules import board, U
    fails = []
    td = tempfile.mkdtemp(prefix='copper_groups_pcbnew_')
    try:
        for old in (False, True):
            p = board(os.path.join(td, f'g{int(old)}.kicad_pcb'),
                      [('INNER', U[5], [U[0], U[2]]), ('OUTER', U[4], [U[5], U[3]])], old=old)
            text = {u: g for u, g in parse_kicad_pcb(p).copper_groups.items()
                    if u in {U[0], U[1], U[2], U[3]}}
            b = pcbnew.LoadBoard(p)
            live = pcbnew_groups(b)
            built = {u: g for u, g in build_pcb_data_from_board(b).copper_groups.items()
                     if u in {U[0], U[1], U[2], U[3]}}
            dialect = 'KiCad 6/7' if old else 'KiCad 8+'
            for label, ok, detail in (
                    (f'{dialect}: the text parser reads what pcbnew holds', text == live, f'{text} vs {live}'),
                    (f'{dialect}: build_pcb_data_from_board carries the same map', built == live,
                     f'{built} vs {live}'),
                    (f'{dialect}: the fixture is not vacuous (a nested member, an outer one, one in none)',
                     live.get(U[0]) == frozenset({'INNER', 'OUTER'}) and live.get(U[3]) == frozenset({'OUTER'})
                     and U[1] not in live, f'{live}')):
                print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + detail}")
                if not ok:
                    fails.append(label)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print(f"\n{'FAIL' if fails else 'PASS'}: {len(fails)} failure(s)")
    return 1 if fails else 0


if __name__ == '__main__':
    try:
        import pcbnew  # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    sys.exit(run())
