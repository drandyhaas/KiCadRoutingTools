#!/usr/bin/env python3
"""#2066 CLI/GUI parity: the Planes tab refuses a malformed design brief
before the run, as route_planes.py does.

With --stitch-vias or --stitch-edge-fence, route_planes.py reads the board's
design brief keep_away (`keep_away.read_brief_keep_away`) and refuses a brief
it cannot read with a usage error before parsing the board. create_plane
reads the same brief for the stitch pass, so the Planes tab used to start the
run and fail only after the pours, as a generic "Plane operation failed".

The gate copies an in-repo board beside a brief that is not JSON, builds a
headless RoutingDialog on it, gives the Planes tab one plane assignment and
presses its action:
  * with stitch vias on (and with the edge fence on), the tab shows
    "Invalid Keep-away Rule" and starts no run;
  * with both off, the brief is not consulted (the CLI reads it only for
    the stitch pass), so no keep-away refusal is shown.
The CLI half is run too: route_planes.py exits 2 naming the brief.

ipc-migration: the dialog runs over the fake-IPC board
(`tests/gui_parity/fake_ipc_board.py`) and is this branch's
`routing_dialog.RoutingDialog` (main's `swig_gui`), its PCBData from
`build_pcb_data_like_ipc`. Every arm runs on this front. The stitching-off arm
also asserts the press reached the (stubbed) run, so "not consulted" cannot
pass on an earlier refusal.

Needs KiCad's wx and kipy; exits 2 (NOT a pass) when none is found.

    python3 tests/gui_parity/test_2066_planes_brief_refusal_gui.py
"""
import glob
import os
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from kicad_locate import path_version_key  # noqa: E402
del sys.path[0]    # main() orders its own sys.path below

KICAD_PYTHONS = [
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3",
    "/usr/bin/python3",
    os.path.expandvars(r"C:\Program Files\KiCad\bin\python.exe"),
    *sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\python.exe"),
           key=path_version_key, reverse=True),
]
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')
FAILS = []


def _reexec():
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import wx, kipy'],
                          capture_output=True).returncode == 0:
            argv = [cand, '-X', 'utf8', os.path.abspath(__file__)] + sys.argv[1:]
            sys.exit(subprocess.run(argv).returncode)
    print("NOT RUN: no python with wx and kipy found (exit 2, not a pass)")
    sys.exit(2)


def check(name, cond, detail=''):
    print(f"  {'ok  ' if cond else 'FAIL'}  {name}" + (f"  -- {detail}" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def _press(board_path, stitch_vias, fence):
    """Press the Planes action on a headless dialog; return (message box
    titles shown, whether the run was started)."""
    import wx
    from fake_ipc_board import install as install_fake_board, build_pcb_data_like_ipc
    # routing_dialog.py is this branch's swig_gui.py (renamed by the IPC port).
    from kicad_routing_plugin import routing_dialog
    install_fake_board(board_path)
    dialog = routing_dialog.RoutingDialog(None, build_pcb_data_like_ipc(board_path),
                                          board_path)
    wx.GetApp().ProcessPendingEvents()
    titles = []
    try:
        planes = dialog.planes_tab
        planes.assignment_panel.set_assignments([(['GND'], ['B.Cu'])])
        planes.create_options.stitch_vias.SetValue(stitch_vias)
        planes.create_options.stitch_edge_fence.SetValue(fence)
        started = []
        # Stop at the run itself: the refusal must come before it.
        planes._run_planes_operation = lambda *a, **k: started.append(1)
        planes._poll_operation = lambda *a, **k: None
        wx.MessageBox = lambda msg, title='', *a, **k: titles.append(title) or wx.OK
        planes._on_action(None)
        if getattr(planes, '_routing_thread', None) is not None:
            planes._routing_thread.join(10)
        return titles, bool(started)
    finally:
        dialog.Destroy()


def main():
    try:
        import wx  # noqa: F401
        import kipy  # noqa: F401
    except ImportError:
        _reexec()
    import wx
    sys.path.insert(0, REPO)
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    sys.path.insert(0, os.path.join(REPO, 'tests', 'gui_parity'))

    with tempfile.TemporaryDirectory() as td:
        board = os.path.join(td, 'board.kicad_pcb')
        subprocess.run([sys.executable, os.path.join(REPO, 'py_router', 'copy_board.py'),
                        BOARD, board], check=True, capture_output=True)
        with open(os.path.join(td, 'board.design-brief.json'), 'w') as fh:
            fh.write('{ this is not json')

        cli = subprocess.run(
            [sys.executable, os.path.join(REPO, 'py_router', 'route_planes.py'), board,
             os.path.join(td, 'out.kicad_pcb'), '--nets', 'GND', '--plane-layers', 'B.Cu',
             '--stitch-vias'], capture_output=True, text=True)
        check('CLI: --stitch-vias refuses the brief (exit 2, named)',
              cli.returncode == 2 and 'design brief' in cli.stderr,
              f'rc={cli.returncode} stderr={cli.stderr[-300:]}')

        app = wx.App(False)  # noqa: F841 - must outlive the dialogs
        wx.Log.SetActiveTarget(wx.LogStderr())
        for label, sv, fence in (('stitch vias', True, False),
                                 ('edge fence', False, True)):
            titles, started = _press(board, sv, fence)
            check(f'GUI, {label} on: "Invalid Keep-away Rule" shown',
                  'Invalid Keep-away Rule' in titles, repr(titles))
            check(f'GUI, {label} on: no run started', not started)
        titles, started = _press(board, False, False)
        check('GUI, stitching off: the brief is not consulted',
              'Invalid Keep-away Rule' not in titles, repr(titles))
        check('GUI, stitching off: the press reached the run (no other refusal)',
              started and not titles, f'started={started} titles={titles!r}')

    if FAILS:
        print(f"\nFAIL ({len(FAILS)}): " + "; ".join(FAILS))
        return 1
    print("\nPASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
