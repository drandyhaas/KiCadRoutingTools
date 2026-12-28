#!/usr/bin/env python3
"""The plugin puts tracks at a net tie before the tied pad, as the commands do.

KiCad's DRC accepts such a track only where its uuid sorts before the pad's
(py_router/net_tie_order.py). The commands change it on the board they write;
every tab of the plugin that adds copper ends in `gui_utils.refill_all_zones`,
which asks the same of the live board (`order_net_ties`). From KiCad 10.0.6 on a
plugin can set a uuid; on an older one the copper stays and the run says so.

    python3 tests/gui_parity/test_net_tie_order_gui.py      # exit 77 without pcbnew
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests')):
    sys.path.insert(0, _sub)
FAILS = []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def main():
    try:
        import pcbnew
    except ImportError:
        from kicad_locate import kicad_python_candidates
        for python in kicad_python_candidates():
            if os.path.exists(python) and subprocess.run([python, '-c', 'import pcbnew'], capture_output=True).returncode == 0:
                return subprocess.call([python, os.path.abspath(__file__)])
        print('SKIP: no KiCad python')
        return 77
    import test_1737_net_tie_landing_order as shunt
    from kicad_routing_plugin.gui_utils import refill_all_zones
    print(f'KiCad {pcbnew.GetBuildVersion()}')
    with tempfile.TemporaryDirectory() as td:
        path = shunt.board(td, 'straddle', shunt.AFTER)
        board = pcbnew.LoadBoard(path)
        far = pcbnew.PCB_TRACK(board)
        far.SetStart(pcbnew.VECTOR2I_MM(2, 2))
        far.SetEnd(pcbnew.VECTOR2I_MM(4, 2))
        far.SetNetCode(next(t for t in board.GetTracks()).GetNetCode())
        board.Add(far)
        elsewhere, said = far.m_Uuid.AsString(), io.StringIO()
        with contextlib.redirect_stdout(said):
            refill_all_zones(board)
        its = {t.GetStart().x: t.m_Uuid.AsString() for t in board.GetTracks()}
        landing = its[pcbnew.FromMM(10)]
        check('a track of the net elsewhere keeps its uuid', its[pcbnew.FromMM(2)] == elsewhere)
        if hasattr(far, 'SetUuid'):
            # Mutation: no `order_net_ties` in refill_all_zones -- the uuid it was loaded with.
            check("the landing track sorts before the supply pad's", landing < shunt.PARTNER_UUID, landing)
            out = os.path.join(td, 'saved.kicad_pcb')
            pcbnew.SaveBoard(out, board, aSkipSettings=True)
            cli = shunt.kicad_cli()
            if cli:
                check('KiCad reports the board as it was', bool(shunt.kicad_items(cli, path)))
                check('...and accepts the one the plugin saved', not shunt.kicad_items(cli, out))
        else:
            check('the landing track stays as it is', landing == shunt.AFTER, landing)
            check('...and the run says so', 'at net ties stand after the pad' in said.getvalue(), said.getvalue())
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
