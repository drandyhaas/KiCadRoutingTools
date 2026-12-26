"""KiCad Routing Tools - IPC plugin entry point.

KiCad 10+ spawns this script as a separate process when the user clicks the
plugin's action button. The script connects back to KiCad over the IPC
socket (env vars KICAD_API_SOCKET + KICAD_API_TOKEN), reads the open board,
shows the wxPython RoutingDialog, and applies the user's routing results
back via a single commit.

Diagnostics
-----------
KiCad swallows stdout/stderr from spawned plugin processes. Everything
this entry point does is also appended to ``~/.kicad_routing_tools.log``
so a stuck/crashed launch can be inspected after the fact.

To run from the command line during development:

    1. Launch KiCad 10 and open a board.
    2. Make sure the IPC API is enabled in Preferences → Plugins.
    3. Export the IPC env vars from the same shell KiCad is running in,
       or have KiCad spawn this script directly.
    4. python kicad_routing_plugin/ipc_entry.py
"""

from __future__ import annotations

import os
import sys
import traceback
from datetime import datetime


# wxPython 4.2 raises an assertion when a sizer combines wxEXPAND with
# alignment flags (wxALIGN_*). The dialog was written against an older,
# laxer wx and trips this in many places. Suppress the new check rather
# than auditing 2500 lines of layout code as part of the IPC migration.
# The env var must be set BEFORE wx is imported. We also call
# wx.SizerFlags.DisableConsistencyChecks() later as a belt-and-suspenders.
os.environ.setdefault("WXSUPPRESS_SIZER_FLAGS_CHECK", "1")


# Make sure the plugin's parent directory is on sys.path so `kicad_parser`,
# `kicad_ipc_adapter`, `routing_defaults`, etc. import cleanly when KiCad
# spawns this script with the cwd set somewhere else.
_PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_PLUGIN_DIR)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)
if _PLUGIN_DIR not in sys.path:
    sys.path.insert(0, _PLUGIN_DIR)
# ...and the #522 layout's engine and its siblings, as routing_dialog adds
# them: the entry reads the board (`kicad_parser`, in py_router/) BEFORE it
# imports the dialog, so without them a plugin KiCad launched died on
# `No module named 'kicad_parser'` before any window opened (measured in
# KiCad 11.0.0-rc1's GUI; the gates never saw it, as they set their own
# path). The isdir() guards keep a flat layout working.
_ENGINE_DIR = os.path.join(_ROOT_DIR, "py_router")
if os.path.isdir(_ENGINE_DIR) and _ENGINE_DIR not in sys.path:
    sys.path.insert(0, _ENGINE_DIR)
for _sib in ("py_placer", "py_tools"):
    _d = os.path.join(_ROOT_DIR, _sib)
    if os.path.isdir(_d) and _d not in sys.path:
        sys.path.append(_d)


def resolve_rust_binary(rust_dir=None):
    """Give the Rust router its canonical name, as main's root __init__ does
    for the SWIG build: a PCM zip ships every platform's binary under a
    platform-suffix name (grid_router-macos-arm64.so, ...), and `import
    grid_router` finds only grid_router.so / .pyd. Copies the one for this
    platform into place; a no-op when the canonical file is there (a dev
    install, or a second launch). Returns the canonical path, or None when
    there is none to give.

    The IPC port deleted that root __init__ (the SWIG registration), and
    with it this step: the IPC build installed from its PCM zip in KiCad
    11.0.0-rc1 opened its dialog and refused every route with "Rust router
    module not found"."""
    import platform
    import shutil
    rust_dir = rust_dir or os.path.join(_ROOT_DIR, "rust_router")
    if not os.path.isdir(rust_dir):
        return None
    canonical = os.path.join(
        rust_dir, "grid_router.pyd" if sys.platform == "win32" else "grid_router.so")
    if os.path.exists(canonical):
        return canonical
    machine = platform.machine().lower()
    candidates = []
    if sys.platform == "darwin":
        if machine == "arm64":
            candidates = ["grid_router-macos-arm64.so"]
        elif machine in ("x86_64", "amd64"):
            candidates = ["grid_router-macos-x86_64.so"]
    elif sys.platform.startswith("linux") and machine in ("x86_64", "amd64"):
        candidates = ["grid_router-linux-x86_64.so"]
    elif sys.platform == "win32" and machine in ("amd64", "x86_64"):
        candidates = ["grid_router-windows-x86_64.pyd"]
    for name in candidates:
        src = os.path.join(rust_dir, name)
        if os.path.exists(src):
            try:
                shutil.copy2(src, canonical)
                return canonical
            except OSError:
                return None
    return None


resolve_rust_binary()


_LOG_PATH = os.path.expanduser("~/.kicad_routing_tools.log")
# Tracks which KiCad PID owns the on-disk log + settings. When KiCad is
# restarted (or the user is launching the plugin for the first time after
# a reboot) we wipe both files so nothing persists across sessions — that
# matches the SWIG plugin's behaviour, where settings lived only as
# class-level attributes that died with KiCad's process.
_SESSION_STAMP_PATH = os.path.expanduser("~/.kicad_routing_tools.session")


def _reset_session_state_if_new_kicad() -> None:
    """Clear log + settings if KiCad's PID changed since the previous run."""
    current = str(os.getppid())
    previous = None
    try:
        with open(_SESSION_STAMP_PATH, "r", encoding="utf-8") as f:
            previous = f.read().strip()
    except FileNotFoundError:
        previous = None
    except Exception:
        previous = None

    if previous != current:
        # New KiCad session — wipe any state lingering from a prior session.
        # Absolute import (ipc_entry runs as a top-level script).
        import ipc_settings_store
        for path in (_LOG_PATH, ipc_settings_store.path()):
            try:
                os.remove(path)
            except FileNotFoundError:
                pass
            except Exception:
                pass

    try:
        with open(_SESSION_STAMP_PATH, "w", encoding="utf-8") as f:
            f.write(current)
    except Exception:
        pass


def _log(msg: str) -> None:
    """Append a line to the diagnostic log. Best-effort; never throws."""
    try:
        with open(_LOG_PATH, "a", encoding="utf-8") as f:
            f.write(f"[{datetime.now().isoformat(timespec='seconds')}] {msg}\n")
    except Exception:
        pass


class _TeeStream:
    """File-like wrapper that mirrors writes to both the original stream and
    the diagnostic log file.

    KiCad swallows the spawned plugin's stdout/stderr, so any print() from
    the adapter / kicad_parser / routing-core would otherwise be invisible.
    Wiring sys.stdout / sys.stderr through this class makes those messages
    show up in ~/.kicad_routing_tools.log.
    """

    def __init__(self, original, prefix: str = ""):
        self._original = original
        self._prefix = prefix

    def write(self, data: str) -> int:
        try:
            self._original.write(data)
        except Exception:
            pass
        for line in (data.rstrip("\n").splitlines() if data else []):
            if line.strip():
                _log(f"{self._prefix}{line}")
        return len(data) if data else 0

    def flush(self) -> None:
        try:
            self._original.flush()
        except Exception:
            pass

    def __getattr__(self, name):
        return getattr(self._original, name)


def _tee_stdout_stderr_to_log() -> None:
    """Mirror stdout/stderr writes into the diagnostic log file."""
    sys.stdout = _TeeStream(sys.stdout, prefix="[stdout] ")
    sys.stderr = _TeeStream(sys.stderr, prefix="[stderr] ")


def hide_plugins_from_kicad_cli() -> None:
    """The `kicad-cli` calls of this process and its children get a documents
    folder with no plugin in it.

    Each program of KiCad 11 looks after the installed plugins' environments
    as it starts, `kicad-cli version` too. One made by a Python older than
    3.11 it can take for another interpreter's (11.0.0-rc1 does with macOS'
    own 3.9, which it picks by itself) and deletes it, and a kicad-cli has
    ended before it is made anew: after the engine's first check against
    KiCad no step could start any more, for the Python it runs under was
    gone."""
    import tempfile
    # (a user's own: Linux has one temporary folder for all)
    mine = f"_{os.getuid()}" if hasattr(os, "getuid") else ""
    docs = os.path.join(tempfile.gettempdir(), "krt_kicad_documents" + mine)
    try:
        os.makedirs(docs, exist_ok=True)
        os.environ["KICAD_DOCUMENTS_HOME"] = docs
    except OSError as e:
        _log(f"no documents folder for kicad-cli ({e})")


def use_this_kicads_cli(kicad) -> None:
    """KICAD_CLI = the `kicad-cli` of the KiCad this plugin talks to, for the
    engine's checks and every child it starts (kicad_oracle.find_kicad_cli).
    They run on copies of the board that this KiCad writes, and the search
    takes the first kicad-cli it finds: with KiCad 10 in its usual place and
    11 beside it that was 10's, which cannot read them. One that is set
    already stands."""
    if os.environ.get("KICAD_CLI"):
        return
    try:
        path = kicad.get_kicad_binary_path("kicad-cli")
    except Exception as e:                                       # noqa: BLE001
        _log(f"KiCad does not name its kicad-cli ({e}); the engine searches for one")
        return
    if path and os.path.isfile(path):
        os.environ["KICAD_CLI"] = path
        _log(f"KICAD_CLI={path}")


def _activate_macos_app() -> None:
    """Force the spawned process to become the frontmost macOS app.

    Without this, the wx dialog can open behind KiCad and look like nothing
    happened. Best-effort; silently no-op if PyObjC is unavailable.
    """
    if sys.platform != "darwin":
        return
    try:
        from AppKit import NSApplication, NSApplicationActivationPolicyRegular
        app = NSApplication.sharedApplication()
        app.setActivationPolicy_(NSApplicationActivationPolicyRegular)
        app.activateIgnoringOtherApps_(True)
        _log("macOS: activation policy set to Regular, activated")
    except Exception as e:
        _log(f"macOS activation skipped (PyObjC not available?): {e}")


def main() -> int:
    # Wipe log + settings if KiCad's PID changed since the previous run, so
    # nothing persists across KiCad sessions (matches the old SWIG plugin's
    # behaviour where state lived only as class attributes on the
    # ActionPlugin subclass and died with KiCad's process).
    _reset_session_state_if_new_kicad()
    hide_plugins_from_kicad_cli()

    _tee_stdout_stderr_to_log()
    _log("=" * 60)
    _log(f"ipc_entry start, pid={os.getpid()}, cwd={os.getcwd()}, ppid={os.getppid()}")
    _log(f"sys.executable={sys.executable}")
    _log(f"sys.path[0:3]={sys.path[0:3]}")
    _log(f"KICAD_API_SOCKET={os.environ.get('KICAD_API_SOCKET', '<unset>')}")
    _log(f"KICAD_API_TOKEN present: {bool(os.environ.get('KICAD_API_TOKEN'))}")

    # wx is required by every dialog; fail fast if it's not in the venv.
    try:
        import wx
        _log(f"wx imported, version={wx.version()}")
    except ImportError as e:
        _log(f"FATAL: wxPython not installed: {e}")
        return 2

    # Disable wxPython 4.2's sizer-flags consistency assertion — see the
    # WXSUPPRESS_SIZER_FLAGS_CHECK comment at the top of this file.
    try:
        wx.SizerFlags.DisableConsistencyChecks()
        _log("wx.SizerFlags consistency checks disabled")
    except AttributeError:
        # Older wxPython without this API — the env var is enough.
        pass

    # Build the wx.App before any wx.MessageBox / Dialog call.
    app = wx.App(False)
    _activate_macos_app()

    # Connect to KiCad over IPC and grab the open board.
    try:
        from kicad_ipc_adapter import connect, get_board
        _log("connecting to KiCad over IPC...")
        kicad = connect()
        use_this_kicads_cli(kicad)
        _log("connected; fetching board...")
        board = get_board(kicad)
        _log(f"board={board!r}")
    except Exception as e:
        tb = traceback.format_exc()
        _log(f"IPC connect failed:\n{tb}")
        wx.MessageBox(
            f"Could not connect to KiCad over IPC:\n\n{e}\n\n"
            f"See {_LOG_PATH} for details.",
            "KiCadRoutingTools — IPC error",
            wx.OK | wx.ICON_ERROR,
        )
        return 3

    if board is None:
        _log("No board open")
        wx.MessageBox(
            "No board is currently open.\nPlease open a PCB file first.",
            "No Board",
            wx.OK | wx.ICON_WARNING,
        )
        return 4

    # Read the board into PCBData (the project's internal representation).
    try:
        _log("building PCBData...")
        from kicad_parser import build_pcb_data_from_board
        pcb_data = build_pcb_data_from_board(board)
        nets_with_pads = sum(1 for n in pcb_data.nets.values() if len(n.pads) >= 2)
        total_pads = sum(len(fp.pads) for fp in pcb_data.footprints.values())
        _log(f"PCBData built: {len(pcb_data.footprints)} footprints, "
             f"{total_pads} pads, "
             f"{len(pcb_data.nets)} nets ({nets_with_pads} with >=2 pads), "
             f"{len(pcb_data.segments)} segments")
    except Exception as e:
        tb = traceback.format_exc()
        _log(f"build_pcb_data_from_board failed:\n{tb}")
        wx.MessageBox(
            f"Failed to read board data:\n\n{e}\n\nSee {_LOG_PATH} for details.",
            "Board Read Error",
            wx.OK | wx.ICON_ERROR,
        )
        return 5

    # Resolve the board's absolute filesystem path. kipy.Board.name is just
    # the basename; the full path comes from kicad.get_open_documents()
    # (best-effort — see kicad_ipc_adapter.get_board_full_path). We need an
    # absolute path for the schematic-dir picker, _validate_pcb_data, etc.
    board_filename = ""
    try:
        from kicad_ipc_adapter import get_board_full_path
        full = get_board_full_path(kicad)
        if full:
            board_filename = full
    except Exception as e:
        _log(f"get_board_full_path failed: {e}")
    if not board_filename:
        for attr in ("filename", "file_name", "path", "name"):
            v = getattr(board, attr, None)
            if isinstance(v, str) and v:
                board_filename = v
                break
    _log(f"board_filename={board_filename!r}")

    # Construct + show the routing dialog. RoutingDialog.__init__ is large
    # (loads nets, builds fanout/differential/planes panels, etc.) and any
    # exception there used to take the whole process down silently.
    # Absolute import (not `from . import`) — KiCad runs this file as a
    # top-level script with no parent package, so relative imports fail.
    # _PLUGIN_DIR is on sys.path (see the top of this file).
    import ipc_settings_store
    saved_settings = ipc_settings_store.load()
    _log(f"loaded {len(saved_settings)} saved-settings keys "
         f"from {ipc_settings_store.path()}")

    # Pre-select the nets the user has selected in the PCB editor (issue #6).
    preselected_nets = set()
    try:
        from kicad_ipc_adapter import get_selected_net_names
        preselected_nets = get_selected_net_names(board)
        if preselected_nets:
            _log(f"preselected {len(preselected_nets)} net(s) from board selection")
    except Exception as e:
        _log(f"selection read failed: {e}")

    try:
        _log("constructing RoutingDialog...")
        from kicad_routing_plugin.routing_dialog import RoutingDialog
        dlg = RoutingDialog(None, pcb_data, board_filename,
                             saved_settings=saved_settings,
                             preselected_nets=preselected_nets)
        dlg._ipc_board = board
        dlg._ipc_kicad = kicad
        _log("RoutingDialog constructed; calling Raise() + ShowModal()")
    except Exception as e:
        tb = traceback.format_exc()
        _log(f"RoutingDialog __init__ failed:\n{tb}")
        wx.MessageBox(
            f"Failed to build the routing dialog:\n\n{e}\n\n"
            f"Full traceback in {_LOG_PATH}",
            "Dialog Error",
            wx.OK | wx.ICON_ERROR,
        )
        return 6

    try:
        # Give the dialog focus on macOS; ShowModal blocks until close.
        app.SetTopWindow(dlg)
        try:
            dlg.Raise()
        except Exception:
            pass
        dlg.ShowModal()
        _log("ShowModal returned cleanly")
    except Exception as e:
        tb = traceback.format_exc()
        _log(f"ShowModal failed:\n{tb}")
        wx.MessageBox(
            f"Routing dialog crashed:\n\n{e}\n\nSee {_LOG_PATH} for details.",
            "Dialog Crash",
            wx.OK | wx.ICON_ERROR,
        )
        return 7
    finally:
        # Snapshot settings (window size/pos + all dialog state) to disk
        # before destruction so the next launch can restore them.
        try:
            if ipc_settings_store.save(dlg.get_settings()):
                _log(f"settings saved to {ipc_settings_store.path()}")
        except Exception as e:
            _log(f"could not capture settings on exit: {e}")
        try:
            dlg.Destroy()
        except Exception:
            pass
        # Close the IPC connection explicitly so KiCad releases its end of
        # the socket. Without this, KiCad may sit in its shutdown path
        # waiting for the plugin to drop the connection.
        try:
            from kicad_ipc_adapter import close_connection
            close_connection()
            _log("IPC connection closed")
        except Exception as e:
            _log(f"close_connection failed: {e}")
        _log("ipc_entry exiting")

    return 0


if __name__ == "__main__":
    sys.exit(main())
