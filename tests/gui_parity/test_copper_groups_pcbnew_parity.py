#!/usr/bin/env python3
"""A track's and a via's KiCad groups: the text parser against pcbnew.

`PCBData.copper_groups` (kicad_parser.extract_copper_groups) is what a rule's
memberOfGroup() reads of a track or a via. Both parse paths fill it from the
board file's text -- the pcbnew path re-reads the file, as it does for a
part's groups -- so this gate asks pcbnew itself: every track's and via's
groups, its parent group and each enclosing one up the chain, must be the
names the text parser read for its uuid, on a board with nested groups in
both file dialects; and `build_pcb_data_from_board` must carry the same map.

ipc-migration: `build_pcb_data_from_board` is the KIPY builder here, the
GUI's read of the open board. It reads the groups from the file the adapter
names as the open document (`_ipc_board_path`: a kipy board has no
GetFileName, and calling it lost every group), so its arm builds the board's
tracks by hand from REAL kipy objects (tests/gui_parity/kipy_hand_board.py,
each with its uuid), names the fixture file as the document, and asks the
builder for the map -- and each track it built for its groups by its own uuid
(`copper_groups_of`, what memberOfGroup() reads). pcbnew stays the truth, as
on main: it is asked what the FILE holds, and nothing under test runs in it.
NOT COVERED: an unsaved board's groups (the builder reads the saved file).

Needs pcbnew and kipy (KiCad's python with kicad-python); re-execs into it
automatically. Does not self-skip: a gate that exits 0 without running
reports what it guards as checked.

    python3 tests/gui_parity/test_copper_groups_pcbnew_parity.py
"""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'tests'))
sys.path.insert(0, os.path.join(REPO, 'tests', 'gui_parity'))
sys.path.insert(0, REPO)

NEEDS = 'import pcbnew, kipy'


def _reexec_into_kicad():
    from headless_plan import KICAD_PYTHONS
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        r = subprocess.run([cand, '-c', NEEDS], capture_output=True)
        if r.returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode)
    print(f"ERROR: no python with pcbnew + kipy found ({NEEDS}); this gate does not self-skip")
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


#: the fixture's tracks (test_copper_group_rules.board): (y, net, uuid index)
TRACKS = ((5, 'FAST_A', 0), (5.427, 'SLOW', 1), (10, 'FAST_B', 2), (10.427, 'SLOW', 3))


def ipc_build(path, U):
    """The IPC front's PCBData of the fixture: its tracks as kipy Tracks, the
    builder naming `path` as the open document."""
    import kipy_hand_board as kh
    b = kh.HandBoard(('FAST_A', 'SLOW', 'FAST_B'),
                     enabled=[kh.bt.BL_F_Cu, kh.bt.BL_B_Cu, kh.bt.BL_Edge_Cuts])
    for y, net, i in TRACKS:
        b.track((5, y), (15, y), 0.127, kh.bt.BL_F_Cu, net, U[i])
    with contextlib.redirect_stdout(io.StringIO()):
        return kh.build(b, path)


def run():
    import pcbnew
    from kicad_parser import parse_kicad_pcb, copper_groups_of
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
            ipc = ipc_build(p, U)
            built = {u: g for u, g in ipc.copper_groups.items()
                     if u in {U[0], U[1], U[2], U[3]}}
            by_item = {s.uuid.lower(): copper_groups_of(ipc, s) for s in ipc.segments
                       if not getattr(s, 'graphic', False) and copper_groups_of(ipc, s)}
            dialect = 'KiCad 6/7' if old else 'KiCad 8+'
            for label, ok, detail in (
                    (f'{dialect}: the text parser reads what pcbnew holds', text == live, f'{text} vs {live}'),
                    (f'{dialect}: the IPC builder (build_pcb_data_from_board over kipy) carries the same map',
                     built == live, f'{built} vs {live}'),
                    (f'{dialect}: ...and each track it built resolves those groups by its own uuid',
                     by_item == live, f'{by_item} vs {live}'),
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
        import kipy  # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    sys.exit(run())
