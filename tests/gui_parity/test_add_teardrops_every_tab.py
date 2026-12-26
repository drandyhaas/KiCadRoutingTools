#!/usr/bin/env python3
"""The "Add teardrops" box works on every tab that lays copper.

The command line's steps set teardrops in the file they write (--add-teardrops).
The window lays its copper on the live board and writes no file, so each tab's
apply sets them itself. On the Route and Differential tabs none did: the box was
read, handed to the engine and lost there.

Drives the real apply of each tab on a headless RoutingDialog (no routing: empty
results), the box on and off.

ipc-migration: a tab sets them by kicad_ipc_adapter.apply_teardrops. On a REAL
KiCad 11 (the api-server lane) every pad and via of the board has them with the
box on and none with it off; the stand-in of fake_ipc_board.py has no teardrops,
so beside it each tab must ASK for them, once with the box on and not without
(the call itself: tests/test_ipc_changes_refused.py, arm 6).

    python3 -X utf8 tests/gui_parity/test_add_teardrops_every_tab.py
"""
import contextlib
import io
import os
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), HERE]
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')
REAL = bool(os.environ.get('KRT_IPC_API_SERVER'))

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def with_teardrops(board):
    """(pads with teardrops, pads, vias with teardrops, vias) of the open board"""
    from kipy.board_types import PadTeardropMode
    pads, vias = ([it.teardrop.mode == PadTeardropMode.PTM_ENABLED for it in items] for items in (board.get_pads(), board.get_vias()))
    return sum(pads), len(pads), sum(vias), len(vias)


def applied(path, tab, box):
    """A copy of PATH opened in a headless dialog, the box set to BOX, TAB's own apply run with nothing to add:
    (how often the tab asked for teardrops, with_teardrops of the board or None beside the stand-in)"""
    import shutil
    import wx
    import fake_ipc_board
    import kicad_ipc_adapter as adapter
    import kicad_parser
    from kicad_routing_plugin import routing_dialog
    live = os.path.join(tempfile.mkdtemp(prefix='teardrops_'), 'b.kicad_pcb')
    shutil.copy(path, live)
    board = fake_ipc_board.install(live)
    asked, real = [], adapter.apply_teardrops
    adapter.apply_teardrops = lambda b: asked.append(1) or (real(b) if REAL else (0, 0))
    dialog = routing_dialog.RoutingDialog(None, kicad_parser.build_pcb_data_from_board(board), live)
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
        return len(asked), with_teardrops(board) if REAL else None
    finally:
        adapter.apply_teardrops = real
        dialog.Destroy()


def main():
    try:
        import kipy                                             # noqa: F401
        import wx
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(os.path.abspath(__file__))
        print('SKIP: no python with wx + kipy found (this gate drives the plugin)')
        return 77
    app = wx.App(False)                                                  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    wx.MessageBox = lambda *a, **k: wx.OK                                # (a tab tells its result in a box and waits for its button)
    from kicad_writer import add_tracks_and_vias_to_pcb
    path = os.path.join(tempfile.mkdtemp(prefix='teardrops_'), 'in.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        add_tracks_and_vias_to_pcb(BOARD, path, [], [{'x': 100, 'y': 100, 'size': 0.6, 'drill': 0.3, 'layers': ['F.Cu', 'B.Cu'], 'net_id': 1}])
    for tab in ('Route', 'Differential', 'Planes', 'Fanout'):
        for box in (True, False):
            with contextlib.redirect_stdout(io.StringIO()):
                asked, got = applied(path, tab, box)
            check(asked == int(box), f'{tab} tab, the box {"on" if box else "off"}: it asks for teardrops {"once" if box else "not at all"}', asked)
            if REAL:
                check(got[1] > 0 < got[3] and (got[0], got[2]) == ((got[1], got[3]) if box else (0, 0)),
                      f'   and {"every pad and via" if box else "none"} of the board has them', got)
    print(f'{len(FAILURES)} failure(s)')
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
