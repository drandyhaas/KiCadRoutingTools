#!/usr/bin/env python3
"""The "Add teardrops" box works on every tab that lays copper.

The command line's steps set teardrops in the file they write (--add-teardrops).
The window lays its copper on the live board and writes no file, so each tab's
apply sets them itself. On the Route and Differential tabs none did: the box was
read, handed to the engine and lost there.

Drives the real apply of each tab on a headless RoutingDialog (no routing: empty
results), the box on and off. On, every pad and every via of the board has them,
as the file the command line's writer gives has when KiCad reads it; off, none.

    python3 -X utf8 tests/gui_parity/test_add_teardrops_every_tab.py
"""
import contextlib
import io
import os
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def with_teardrops(board):
    """(pads with teardrops, pads, vias with teardrops, vias) of a pcbnew board"""
    pads = [p.GetTeardropsEnabled() for fp in board.GetFootprints() for p in fp.Pads()]
    vias = [t.GetTeardropsEnabled() for t in board.GetTracks() if t.GetClass() == 'PCB_VIA']
    return sum(pads), len(pads), sum(vias), len(vias)


def applied(path, tab, box):
    """PATH opened in a headless dialog, the box set to BOX, TAB's own apply run with nothing to add: with_teardrops of the board"""
    import pcbnew
    import wx
    from kicad_parser import build_pcb_data_from_board
    from kicad_routing_plugin import swig_gui
    board = pcbnew.LoadBoard(path)
    pcbnew.GetBoard = lambda: board
    dialog = swig_gui.RoutingDialog(None, build_pcb_data_from_board(board), path)
    wx.GetApp().ProcessPendingEvents()        # (the dialog's own deferred start, while it exists)
    try:
        dialog.add_teardrops_check.SetValue(box)
        if tab == 'Route':
            dialog._apply_results_to_board_body({}, 0, 0, 0.0, dialog._build_routing_config([], []))
        elif tab == 'Differential':
            diff = dialog.differential_tab
            diff._diff_drc_config = dict(diff.get_routing_config())      # (what its Route button stores for its apply)
            diff._apply_results_to_board({})
        elif tab == 'Planes':
            planes = dialog.planes_tab
            planes._plane_drc_config = dict(planes._build_mode_config())
            planes._apply_results_to_board_body()
        else:
            dialog.fanout_tab._apply_fanout_results([], [], fanout_config=dict(dialog.fanout_tab.get_shared_params()))
        return with_teardrops(board)
    finally:
        dialog.Destroy()


def main():
    try:
        import pcbnew
        import wx
    except ImportError:
        import subprocess
        from kicad_exact_fill import find_kicad_python
        kpy = find_kicad_python()
        if kpy is None or os.path.realpath(kpy) == os.path.realpath(sys.executable):
            print('SKIP: no python with pcbnew found')
            return 77
        return subprocess.run([kpy, '-X', 'utf8', os.path.abspath(__file__)]).returncode
    for p in ('', 'py_placer', 'py_tools'):
        sys.path.insert(0, os.path.join(REPO, p))
    from kicad_writer import add_teardrops_to_pads, add_teardrops_to_vias
    app = wx.App(False)                                                  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    wx.MessageBox = lambda *a, **k: wx.OK                                # (a tab tells its result in a box and waits for its button)

    with tempfile.TemporaryDirectory(prefix='teardrops_') as d:
        board = pcbnew.LoadBoard(BOARD)
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pcbnew.VECTOR2I_MM(100, 100))
        via.SetDrill(pcbnew.FromMM(0.3))
        via.SetWidth(pcbnew.FromMM(0.6))
        board.Add(via)
        path, written = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'written.kicad_pcb')
        pcbnew.SaveBoard(path, board)
        start = with_teardrops(pcbnew.LoadBoard(path))
        check(start[0] == start[2] == 0 < start[3], 'the board starts with vias and without teardrops', start)
        text = add_teardrops_to_vias(add_teardrops_to_pads(open(path, encoding='utf-8').read())[0])[0]
        open(written, 'w', encoding='utf-8').write(text)
        want = with_teardrops(pcbnew.LoadBoard(written))
        check(want[0] == want[1] and want[2] == want[3], "the command line's writer: every pad and via has them", want)
        for tab in ('Route', 'Differential', 'Planes', 'Fanout'):
            for box, expect in ((True, want), (False, start)):
                with contextlib.redirect_stdout(io.StringIO()):
                    got = applied(path, tab, box)
                check(got == expect, f'{tab} tab, the box {"on" if box else "off"}: '
                                     f'{"every pad and via" if box else "none"} has teardrops', (got, expect))
    print(f'{len(FAILURES)} failure(s)')
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
