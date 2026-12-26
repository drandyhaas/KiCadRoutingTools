"""
KiCad Routing Tools - wxPython GUI (IPC plugin)

Provides a wx-based dialog for routing configuration. The dialog itself
runs in the IPC-plugin's wx process; all board read/write goes through
`kicad_ipc_adapter`, which wraps the kipy (KiCad IPC) API.
"""

import collections
import os
import re
import sys
import time
import wx
import threading

# Add parent directory to path
PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(PLUGIN_DIR)
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)
# #522 layout: the engine modules live in py_router/ under the repo root.
# The exists() guard keeps a FLAT installed layout (PCM zip) working too.
_ENGINE_DIR = os.path.join(ROOT_DIR, 'py_router')
if os.path.isdir(_ENGINE_DIR) and _ENGINE_DIR not in sys.path:
    sys.path.insert(0, _ENGINE_DIR)
# py_placer/ holds the placement package (placement.groups / .fanout_clearance
# are imported from here) and py_tools/ the instruments. Same exists() guard so
# a FLAT installed layout (PCM zip) keeps working.
for _sib in ('py_placer', 'py_tools'):
    _d = os.path.join(ROOT_DIR, _sib)
    if os.path.isdir(_d) and _d not in sys.path:
        sys.path.append(_d)

import routing_defaults as defaults
from kicad_parser import mm_to_iu
from keep_away_specs import split_keep_away_specs
from routing_exceptions import RoutingCancelled

# What a failed startup check can look like coming out of `import route`.
# SystemExit is the historical form; StartupCheckError is what the checks raise
# now that they no longer kill an importing process (#457 item 3). Tolerant of an
# old startup_checks with no such class, so a stale checkout still imports.
try:
    from startup_checks import StartupCheckError as _StartupCheckError
    _STARTUP_FAILURES = (SystemExit, _StartupCheckError)
except ImportError:  # pragma: no cover - stale checkout
    _STARTUP_FAILURES = (SystemExit,)


from .fanout_gui import NetSelectionPanel
# board_minima_from_live is NOT imported here (IPC): it is main's SWIG twin
# of fix_kicad_drc_settings.scan_board_minima, and exists only to avoid
# re-parsing the board inside a wx TIMER dispatch, where the allocation
# burst tripped a gen0 collection over a stale pcbnew pointer. This front
# writes floors through the CLI's own fix_project_for_output, which scans
# the minima itself when the caller passes none -- so #530's pad-override
# cap arrives here without the twin, and there is no SWIG board to hold.
from .gui_utils import (CANCELLING, StdoutRedirector, WorkerReports, apply_status,
                        discard_run, note_for_the_log)
from .settings_persistence import get_dialog_settings, restore_dialog_settings
from .tab_names import AUTO_PAGE, AUTO_SUBTABS, page_index


def _ipc_board():
    """Return the currently-open kipy board (or None).

    Single point of access so the rest of this module stays agnostic
    about how we reach KiCad.
    """
    try:
        from kicad_ipc_adapter import get_board
        return get_board()
    except Exception:
        return None


def _split_net_list(text):
    """Split a whitespace-separated net-name field, honouring quotes.

    KiCad net names routinely contain SPACES -- any net declared on a sheet with
    a space in its name, e.g. '/Management Interface/VDDA'. The power-nets field
    is whitespace-separated, so a bare split() tore that one net into
    '/Management' and 'Interface/VDDA': 6 names against 5 widths, and
    identify_power_nets raises "patterns (6) and widths (5) must have same
    length". In the GUI that exception killed the routing worker thread after
    the engine had printed its header; the tab re-enabled its button, so the
    AI-tab plan executor recorded the step as FINISHED and moved on. eth_tap
    step 11 silently routed nothing at all -- 2270 segments of signal routing
    lost with no error shown (#493 follow-up).

    shlex.split accepts the plain space-separated form unchanged and additionally
    understands quotes, so a name with spaces survives when written by
    ai_plan (which now quotes) or typed by a user.
    """
    import shlex
    text = (text or '').strip()
    if not text:
        return []
    try:
        return shlex.split(text)
    except ValueError:
        return text.split()   # unbalanced quotes: fall back, never crash routing


def _nm_to_mm(nm):
    """KiCad's integer nanometres -> mm, without the one-ULP multiply error.

    `nm * 1e-6` is NOT the same as `nm / 1e6`: 1e-6 has no exact binary
    representation, so the multiply lands one ULP below the true value for some
    magnitudes (200000 -> 0.19999999999999998, 450000 -> 0.44999999999999996).
    Those values were handed to the routing engines as clearance / via size, so
    the GUI routed against constraints a hair different from the CLI's (#493).
    """
    return nm / 1e6


def net_clearances_file_error(path):
    """Why the Net Clearances File (route.py / route_diff.py / route_planes.py
    --net-clearances) cannot be used, or None when it is empty or loads --
    through the loader the CLI mains call, so a file the CLI would fail on is
    refused here too."""
    path = (path or '').strip()
    if not path:
        return None
    try:
        from list_nets import load_net_clearances
        load_net_clearances(path)
    except (OSError, ValueError) as e:
        return f"Net Clearances File: {e}"
    return None


def explicit_net_clearances(path, pcb_data):
    """{net_id: mm} from the Net Clearances File, or None when it is empty.

    The CLI's --net-clearances semantics: the file's map REPLACES the one the
    tab builds from the board's net classes and is used as given (no class
    clamp, no ceiling), resolved by net NAME against the live board."""
    path = (path or '').strip()
    if not path:
        return None
    from list_nets import load_net_clearances, net_clearance_map_by_name
    out = net_clearance_map_by_name(pcb_data.nets, load_net_clearances(path))
    print(f"Loaded per-net clearances for {len(out)}/{len(pcb_data.nets)} nets "
          f"from {path}")
    return out


#: Pad fields a pose change moves (a rotation swaps the board-space size and
#: tilts the rect; a flip changes the layers; custom pad polygons are global).
_POSE_PAD_FIELDS = ('global_x', 'global_y', 'hole_x', 'hole_y', 'size_x',
                    'size_y', 'rotation', 'rect_rotation', 'polygons', 'layers')
_POSE_FP_FIELDS = ('x', 'y', 'rotation', 'layer', 'locked')


def _sync_footprint_poses(pcb_data, fresh):
    """Copy each footprint's pose, and its pads' pose-dependent geometry, from
    a fresh build of the live board into `pcb_data`, in place (#362).

    The IPC twin of main's gui_utils.sync_footprint_positions_from_board.
    In place because the Pad objects are shared with pcb_data.pads_by_net and
    net.pads, the views the router consults. Pads are matched by ITERATION
    ORDER, not pad number: one footprint routinely carries many pads sharing a
    number (U6 has 11 pads numbered "61"), and the kipy builder walks a
    footprint's pads in one fixed order, so two builds align 1:1. A footprint
    whose pad count changed is left alone rather than mis-aligned. Footprints
    match by PCBData key (#726), which both builds derive the same way.
    Returns the number of footprints synced."""
    n = 0
    for key, fp in (pcb_data.footprints or {}).items():
        nf = (fresh.footprints or {}).get(key)
        if nf is None:
            continue
        for f in _POSE_FP_FIELDS:
            if hasattr(nf, f):
                setattr(fp, f, getattr(nf, f))
        if len(nf.pads) == len(fp.pads):
            for p, np_ in zip(fp.pads, nf.pads):
                for f in _POSE_PAD_FIELDS:
                    if hasattr(np_, f):
                        setattr(p, f, getattr(np_, f))
        n += 1
    return n


def _get_netclass_parameters(class_name, pcb_data=None):
    """Get routing parameters for a specific net class.

    Reads from `pcb_data.netclass_params` which is populated from the
    sibling .kicad_pro JSON during `build_pcb_data_from_board` — kipy's
    `BoardDesignRules` only exposes board-wide minimums + predefined
    sizes, not per-class values.

    Returns:
        dict with keys: track_width, clearance, via_size, via_drill,
        (optionally) diff_pair_width, diff_pair_gap (all in mm).
        Returns None if no per-class info is available.
    """
    if pcb_data is None or not pcb_data.netclass_params:
        return None
    params = pcb_data.netclass_params.get(class_name)
    if params is None:
        params = pcb_data.netclass_params.get("Default")
    if not params:
        return None
    # Merge against safe fallbacks so callers always see the canonical keys.
    out = {
        "track_width": params.get("track_width", 0.25),
        "clearance": params.get("clearance", 0.2),
        "via_size": params.get("via_size", 0.6),
        "via_drill": params.get("via_drill", 0.3),
    }
    for opt in ("diff_pair_width", "diff_pair_gap"):
        if opt in params:
            out[opt] = params[opt]
    return out


def _project_file_minimums():
    """Read board-level minimum constraints from the project file.

    Current kipy releases expose no design-rules API, so fall back to the
    .kicad_pro next to the board: design_settings.rules carries the Board
    Setup -> Design Rules -> Constraints values in mm.
    """
    import json
    import os
    try:
        from kicad_ipc_adapter import get_board_full_path
        board_path = get_board_full_path()
    except Exception:
        return None
    if not board_path:
        return None
    pro_path = os.path.splitext(board_path)[0] + ".kicad_pro"
    if not os.path.isfile(pro_path):
        return None
    try:
        with open(pro_path, "r", encoding="utf-8") as f:
            rules = (json.load(f).get("board", {})
                     .get("design_settings", {}).get("rules", {}))
    except (OSError, ValueError):
        return None

    def _val(key, default):
        v = rules.get(key)
        return float(v) if isinstance(v, (int, float)) else default

    return {
        "min_track_width": _val("min_track_width", 0.1),
        "min_clearance": _val("min_clearance", 0.1),
        "min_via_size": _val("min_via_diameter", 0.4),
        "min_via_drill": _val("min_through_hole_diameter", 0.2),
        "min_hole_to_hole": _val("min_hole_clearance", 0.25),
        "min_copper_edge_clearance": _val("min_copper_edge_clearance", 0.25),
    }


def _get_board_minimum_constraints():
    """Read board-level minimum constraints via kipy design rules.

    Returns:
        dict with min_track_width, min_clearance, min_via_size, min_via_drill,
        min_hole_to_hole, min_copper_edge_clearance (in mm), or None if not
        readable.
    """
    board = _ipc_board()
    if board is None:
        return _project_file_minimums()
    try:
        from kicad_ipc_adapter import ipc_lock
        with ipc_lock():
            dr = board.get_design_rules()
    except Exception:
        # kipy has no design-rules API yet - use the project file instead
        return _project_file_minimums()

    def _mm(*attrs):
        for a in attrs:
            v = getattr(dr, a, None)
            if v is None:
                continue
            if hasattr(v, "x_mm"):
                return float(v.x_mm)
            try:
                iv = int(v)
                # _nm_to_mm, never `* 1e-6`: the multiply lands one ULP low for
                # some magnitudes (200000 -> 0.19999999999999998), and these
                # values become routing clearances/via sizes (#493).
                return _nm_to_mm(iv) if abs(iv) > 1000 else float(iv)
            except (TypeError, ValueError):
                continue
        return None

    return {
        "min_track_width": _mm("min_track_width", "min_trace_width") or 0.1,
        "min_clearance": _mm("min_clearance") or 0.1,
        "min_via_size": _mm("min_via_diameter", "min_via_size") or 0.4,
        "min_via_drill": _mm("min_via_drill", "min_through_drill") or 0.2,
        "min_hole_to_hole": _mm("min_hole_to_hole", "hole_to_hole_min") or 0.25,
        "min_copper_edge_clearance": _mm("min_copper_edge_clearance",
                                          "copper_edge_clearance") or 0.25,
    }


class RoutingDialog(wx.Dialog):
    """Main dialog for configuring and running the router."""

    def __init__(self, parent, pcb_data, board_filename, saved_settings=None,
                 preselected_nets=None):
        # Default dialog size; can be overridden by the user, persisted
        # in the settings file.
        default_size = (800, 800)
        size = default_size
        if saved_settings and 'window_size' in saved_settings:
            try:
                w, h = saved_settings['window_size']
                # Clamp away absurd values (e.g. a corrupted settings file).
                size = (max(400, int(w)), max(300, int(h)))
            except (TypeError, ValueError):
                size = default_size

        super().__init__(
            parent,
            title="KiCad Routing Tools",
            size=size,
            style=wx.DEFAULT_DIALOG_STYLE | wx.RESIZE_BORDER
        )

        # Restore position if we have a previously-saved one (and it's still
        # on-screen). Otherwise we'll Centre() further down.
        self._restored_position = False
        if saved_settings and 'window_position' in saved_settings:
            try:
                x, y = saved_settings['window_position']
                if self._position_is_on_screen(int(x), int(y)):
                    self.SetPosition((int(x), int(y)))
                    self._restored_position = True
            except (TypeError, ValueError):
                pass

        # Get saved transparency or use default
        self._initial_transparency = 240
        if saved_settings and 'window_transparency' in saved_settings:
            self._initial_transparency = saved_settings['window_transparency']

        # Set window transparency (0=fully transparent, 255=opaque)
        self.SetTransparent(self._initial_transparency)

        # Configure tooltip timing (in milliseconds)
        wx.ToolTip.SetDelay(250)       # Delay before showing
        wx.ToolTip.SetAutoPop(10000)   # How long tooltip stays visible
        wx.ToolTip.SetReshow(50)       # Delay when moving between controls

        self.pcb_data = pcb_data
        self.board_filename = board_filename
        self._cancel_requested = False
        self._reports = WorkerReports(self)
        self._log_waiting, self._log_due = collections.deque(), False
        self._routing_thread = None
        self._connectivity_cache = {}  # Cache: net_id -> is_connected
        self._saved_settings = saved_settings  # Settings to restore after init
        # Nets the user selected in the PCB editor before opening the plugin.
        # These pre-check the matching nets for routing (GitHub issue #6).
        self._preselected_nets = set(preselected_nets) if preselected_nets else set()
        self._last_notebook = None  # Track netclass notebook for cleanup
        self._initial_load = True  # Skip board sync on first refresh (data is already current)
        # Per-session "no" responses to the "make a plane first?" suggestion
        # in _on_route, keyed by (net_name, layer) so a user who declines for
        # GND isn't asked again, but is still asked about VCC.
        self._plane_prompt_dismissed = set()

        self._create_ui()
        self._load_nets_immediate()  # Load net names only (fast)
        if not self._restored_position:
            self.Centre()

        # Defer sync and connectivity check until after dialog is shown
        wx.CallAfter(self._deferred_init)

        # Heartbeat: ping KiCad every few seconds and close ourselves if it
        # goes away. IPC plugins run out-of-process; without this the dialog
        # would outlive KiCad with every IPC call silently failing.
        self._ipc_heartbeat_timer = wx.Timer(self)
        self.Bind(wx.EVT_TIMER, self._on_ipc_heartbeat, self._ipc_heartbeat_timer)
        # 1.5s heartbeat — fast enough that KiCad doesn't wait long for our
        # socket to close during its own shutdown, slow enough that the ping
        # load is negligible.
        self._ipc_heartbeat_timer.Start(1500)

    def Destroy(self):
        """Stop the heartbeat first. A top-level window's destruction is
        deferred to idle, so a timer left running fires on the dead dialog in
        the next MainLoop of the same process and crashes it (a headless gate
        that builds a second dialog did)."""
        timer = getattr(self, '_ipc_heartbeat_timer', None)
        if timer is not None:
            timer.Stop()
        return super().Destroy()

    def _on_ipc_heartbeat(self, event):
        """Periodic check that KiCad is still reachable over IPC."""
        # Skip the ping during routing — the worker thread may be holding
        # the IPC lock for an extended period and we don't want the timer
        # to falsely conclude KiCad is gone just because we couldn't acquire
        # the lock quickly.
        if self._routing_thread is not None and self._routing_thread.is_alive():
            return
        try:
            from kicad_ipc_adapter import ping
        except Exception:
            return
        if not ping():
            try:
                self._ipc_heartbeat_timer.Stop()
            except Exception:
                pass
            self._kicad_died()

    def _kicad_died(self):
        """Tear down hard when KiCad disappears.

        Bypasses the normal wx EndModal → Destroy → close_connection()
        path because kicad.close() can block waiting on a half-closed
        socket — KiCad was observed to hang on shutdown when the plugin
        tried to close gracefully at the same time. Save settings inline,
        then os._exit() so the kernel drops our end of the socket and
        KiCad's poll sees the peer disconnect at once.
        """
        import os as _os
        print("Heartbeat: KiCad is no longer reachable over IPC; force-exiting plugin")
        try:
            from .settings_persistence import get_dialog_settings
            from . import ipc_settings_store
            if ipc_settings_store.save(get_dialog_settings(self)):
                print(f"Heartbeat: settings saved to {ipc_settings_store.path()}")
        except Exception as e:
            print(f"Heartbeat: settings save failed: {e}")

        # Try a clean kipy close first — KiCad's API server may handle
        # "client said goodbye" much faster than "client's socket died
        # unexpectedly". close_connection has its own 1-second timeout so
        # this can't hang us. If the close attempt wedges, we still
        # os._exit below.
        try:
            from kicad_ipc_adapter import close_connection
            close_connection(timeout=1.0)
            print("Heartbeat: kipy connection closed")
        except Exception as e:
            print(f"Heartbeat: kipy close failed (continuing to force-exit): {e}")

        # _exit (not sys.exit) because we want NO further cleanup — no
        # atexit hooks, no wx tear-down. The OS drops anything still open
        # as part of process teardown.
        try:
            import sys as _sys
            _sys.stdout.flush(); _sys.stderr.flush()
        except Exception:
            pass
        _os._exit(0)

    @staticmethod
    def _position_is_on_screen(x: int, y: int) -> bool:
        """Return True if (x, y) lands on any currently-attached display.

        Guards against restoring a window onto an unplugged second monitor.
        """
        try:
            for i in range(wx.Display.GetCount()):
                geo = wx.Display(i).GetGeometry()
                if (geo.x <= x < geo.x + geo.width
                        and geo.y <= y < geo.y + geo.height):
                    return True
        except Exception:
            return False
        return False

    def _sync_pcb_data_from_board(self):
        """Sync pcb_data's copper, zones, footprint poses, paste openings and
        `sense:` branches from the live IPC board.

        After applying routes, the on-disk file is stale until the user
        saves; we re-read the board over IPC so the next routing pass and
        the connectivity-check both see new tracks/vias/zones.

        One fresh build_pcb_data_from_board supplies all of it, so a step
        after the first sees what a fresh build sees -- KiCad locks (#521),
        arc pieces, via types (#1268), held copper (#1279) -- which is what
        main's SWIG front reaches with resync_live_copper and its siblings.
        """
        # Clear connectivity cache since board state is changing
        self._connectivity_cache = {}

        try:
            from kicad_ipc_adapter import get_board
            from kicad_parser import build_pcb_data_from_board

            board = get_board()
            if board is None:
                return

            fresh = build_pcb_data_from_board(board)
            self.pcb_data.segments = fresh.segments
            self.pcb_data.vias = fresh.vias
            self.pcb_data.zones = fresh.zones
            # The same PCBData object lives across routing runs; work cached
            # against its old copper (rescue maps, escape memos) must not
            # answer for the board the user has edited since.
            from pcb_modification import bump_copper_epoch
            bump_copper_epoch(self.pcb_data)
            # ...and the memos the epoch does not key: `_protection_map_memo`
            # is keyed on nothing (locks and `sense:` holds decide it), and
            # `_foreign_via_arr_cache` on the via count and the tail via, so a
            # via moved in the editor kept its old position. Dropped as main's
            # resync_live_copper drops them; each is rebuilt on first use.
            from kicad_parser import LIVE_COPPER_MEMOS
            for _memo in LIVE_COPPER_MEMOS:
                vars(self.pcb_data).pop(_memo, None)
            # #980: the input-copper mark names the objects just replaced;
            # the next engine run marks the board it is handed.
            from rip_up_reroute import forget_input_copper
            forget_input_copper(self.pcb_data)
            # #1698: so is the class map a plane step published to the fill
            # model. It belongs to that step's run, as it does on the CLI,
            # where the next step is a fresh process that holds none.
            from plane_fill_model import set_board_net_clearances
            set_board_net_clearances(self.pcb_data, None)
            # Net classes too. They are not board state -- the builder reads
            # them from the sibling .kicad_pro -- but EVERY step rewrites that
            # file with the floors it just routed to (apply_drc_settings_fix,
            # the IPC twin of the CLI's per-step fix_project_for_output). Without
            # this the dialog keeps the map from when it OPENED, so a later step
            # whose geometry is not pinned by an override resolves it from a
            # stale (or, on a board that had no project file at load, EMPTY)
            # netclass and silently falls back to the routing_defaults control
            # value. Measured: the plane step laid 58 GND taps at 0.3 where the
            # CLI -- which re-reads the project file every step, being
            # file-to-file -- used the board's 0.127.
            self.pcb_data.netclass_params = fresh.netclass_params
            self.pcb_data.net_to_class = fresh.net_to_class
            # FOOTPRINT and PAD poses (#362), so a later route step sees a part
            # where optimize_caps, #666's cap move or a manual edit put it, not
            # at its load-time pose. Patched IN PLACE: the Pad objects are
            # shared with pcb_data.pads_by_net and net.pads.
            _sync_footprint_poses(self.pcb_data, fresh)
            # #962: the paste openings follow the parts just synced, or the
            # via-in-paste keep-out and Type VII stamping read them where a
            # moved part used to be.
            self.pcb_data.paste_apertures = fresh.paste_apertures
            # The board's paste, mask and via-protection setup as it stands,
            # and with it how far the pads' mask openings keep other copper
            # off, as main's resync_live_paste_apertures reads both again.
            for _k in ('pad_to_paste_clearance', 'pad_to_paste_clearance_ratio',
                       'via_protection_setup', 'pad_to_mask_clearance',
                       'mask_to_copper_clearance'):
                setattr(self.pcb_data.board_info, _k, getattr(fresh.board_info, _k))
            from mask_openings import set_reach
            set_reach(self.pcb_data.footprints, self.pcb_data.board_info)
            # #1279: the board's `sense:` groups, re-resolved against THIS
            # PCBData's copper, pads and zones (all current by now) -- a group
            # drawn or edited in this session counts at the next step. Not
            # fresh.sense_branches: the resolver tags each sense pad, and those
            # would be the fresh build's Pad objects, not the dialog's.
            try:
                from kicad_parser import kipy_resolve_sense_branches
                kipy_resolve_sense_branches(self.pcb_data, board)
            except Exception as e:
                print(f"Warning: Error resolving sense: groups from board "
                      f"({type(e).__name__}: {e}); sense branches (#1279) are "
                      f"not protected this step")
                self.pcb_data.sense_branches = []
        except Exception as e:
            print(f"Warning: Could not sync from board: {e}")

    def _create_ui(self):
        """Create the dialog UI with tabs for Configure, Advanced, and Log."""
        main_panel = wx.Panel(self)
        main_sizer = wx.BoxSizer(wx.VERTICAL)

        # Create notebook for tabs
        self.notebook = wx.Notebook(main_panel)

        # Tab 1: Auto -- the hands-off front door, first so a fresh dialog
        # opens on it. A nested notebook: "Autorouter" (autoroute.py on a
        # snapshot of the board), "AI Routing" (the route-only AI assistant,
        # issue #40), "AI Placement" (Claude-driven placement runs, issue
        # #481) and "Labels" (Beautify Labels). self.ai_tab /
        # self.placement_tab / self.labels_tab / self.autoroute_tab point at
        # the PANELS inside the nested notebook, so every consumer (settings
        # persistence, _ai_params, resets) reaches them by attribute, never
        # by page index; the page added here is the container.
        ai_container = self._create_ai_tab()
        self.notebook.AddPage(ai_container, AUTO_PAGE)

        # Tab 2: Route (the basic routing parameters)
        config_panel = self._create_config_tab()
        self.route_page = config_panel
        self.notebook.AddPage(config_panel, "Route")

        # Tab 3: Advanced (swappable nets + advanced parameters + options)
        advanced_panel = self._create_advanced_tab()
        self.notebook.AddPage(advanced_panel, "Advanced")

        # Tab 4: Differential
        differential_panel = self._create_differential_tab()
        self.notebook.AddPage(differential_panel, "Differential")

        # Tab 5: Fanout
        self.fanout_tab = self._create_fanout_tab()
        self.notebook.AddPage(self.fanout_tab, "Fanout")

        # Tab 6: Bus -- the bus step (awx/route_bus.py), run as a child process
        self.bus_tab = self._create_bus_tab()
        self.notebook.AddPage(self.bus_tab, "Bus")

        # Tab 7: Planes
        self.planes_tab = self._create_planes_tab()
        self.notebook.AddPage(self.planes_tab, "Planes")

        # Tab 8: Log
        log_panel = self._create_log_tab()
        self.notebook.AddPage(log_panel, "Log")

        # Tab 9: About
        self.about_tab = self._create_about_tab()
        self.notebook.AddPage(self.about_tab, "About")

        # Add notebook to main sizer
        main_sizer.Add(self.notebook, 1, wx.EXPAND | wx.ALL, 5)

        # Bind tab change to validate settings when switching tabs
        self.notebook.Bind(wx.EVT_NOTEBOOK_PAGE_CHANGED, self._on_main_tab_changed)

        # Status bar at bottom
        self.status_bar = wx.StaticText(main_panel, label="")
        main_sizer.Add(self.status_bar, 0, wx.EXPAND | wx.ALL, 5)

        main_panel.SetSizer(main_sizer)

    def _create_about_tab(self):
        """Create the About tab."""
        from .about_tab import AboutTab
        return AboutTab(
            self.notebook,
            on_reset_settings=self._reset_all_settings,
            on_transparency_changed=self._on_transparency_changed,
            initial_transparency=self._initial_transparency,
            on_validate_pcb_data=self._validate_pcb_data
        )

    def _validate_pcb_data(self):
        """Compare IPC-extracted PCBData against file-parsed PCBData."""
        from kicad_parser import parse_kicad_pcb, compare_pcb_data

        if not self.board_filename:
            self._append_log("Validation: Board has no filename (not saved yet). "
                             "Save the board first to enable file-based validation.\n")
            return
        if not os.path.isabs(self.board_filename) or not os.path.isfile(self.board_filename):
            self._append_log(
                f"Validation: '{self.board_filename}' isn't an absolute path to an "
                f"existing file. kicad-python only exposes the basename; the validate "
                f"feature needs the full path. Skipping.\n")
            return

        self._append_log("=== PCB Data Validation ===\n")
        self._append_log(f"Comparing IPC data vs file parse of: {self.board_filename}\n")

        try:
            file_data = parse_kicad_pcb(self.board_filename)
        except Exception as e:
            self._append_log(f"Error parsing file: {e}\n")
            return

        diffs = compare_pcb_data(self.pcb_data, file_data)

        if not diffs:
            self._append_log("PASS: No differences found! IPC data matches file parse.\n")
        else:
            self._append_log(f"Found {len(diffs)} difference(s):\n")
            for diff in diffs:
                self._append_log(f"  - {diff}\n")

        self._append_log("=== Validation Complete ===\n\n")

        # Switch to log tab to show results
        i = page_index(self.notebook, "Log")
        if i is not None:
            self.notebook.SetSelection(i)

    def _on_transparency_changed(self, value):
        """Handle transparency slider change from About tab."""
        self.SetTransparent(value)

    def _create_config_tab(self):
        """Create the Basic tab with basic routing parameters and options."""
        panel = wx.Panel(self.notebook)
        config_sizer = wx.BoxSizer(wx.VERTICAL)
        # GridSizer (vs BoxSizer with proportion=1:1) gives two strictly
        # equal columns regardless of inner content's natural width.
        # wxPython 4.2's BoxSizer is content-aware about minimum sizes and
        # would push the net-selection column wider than the right column
        # because the component dropdown has long label strings.
        h_sizer = wx.GridSizer(rows=1, cols=2, hgap=0, vgap=0)

        # Left side: Net selection
        net_box = wx.StaticBox(panel, label="Net Selection")
        net_sizer = wx.StaticBoxSizer(net_box, wx.VERTICAL)

        self.net_panel = NetSelectionPanel(
            panel, self.pcb_data,
            instructions="Select nets to route...",
            hide_label="Hide connected",
            hide_tooltip="Hide nets that are already fully connected",
            show_hide_checkbox=True,
            show_component_filter=True,
            show_component_dropdown=True,
            min_pads_for_dropdown=3,
            show_hide_differential=True,
            hide_differential_default=False
        )
        self.net_panel.set_selection_changed_callback(self._update_status_bar)
        self.net_panel.set_tabbed_view_changed_callback(self._on_tabbed_view_changed)
        net_sizer.Add(self.net_panel, 1, wx.EXPAND)

        h_sizer.Add(net_sizer, 0, wx.EXPAND | wx.ALL, 5)

        # Right side: Basic parameters, layers, options, progress, buttons (2:1:2 ratio)
        right_sizer = wx.BoxSizer(wx.VERTICAL)
        right_sizer.Add(self._create_parameters_panel(panel), 2, wx.EXPAND | wx.BOTTOM, 5)
        right_sizer.Add(self._create_layers_panel(panel), 1, wx.EXPAND | wx.BOTTOM, 5)
        right_sizer.Add(self._create_basic_options_panel(panel), 2, wx.EXPAND | wx.BOTTOM, 5)
        right_sizer.Add(self._create_progress_panel(panel), 0, wx.EXPAND | wx.BOTTOM, 5)
        right_sizer.Add(self._create_buttons_panel(panel), 0, wx.EXPAND)
        h_sizer.Add(right_sizer, 0, wx.EXPAND | wx.ALL, 5)

        config_sizer.Add(h_sizer, 1, wx.EXPAND | wx.ALL, 5)
        panel.SetSizer(config_sizer)
        return panel

    def _create_parameters_panel(self, panel):
        """Create the parameters panel with basic settings only."""
        param_box = wx.StaticBox(panel, label="Parameters")
        param_box_sizer = wx.StaticBoxSizer(param_box, wx.VERTICAL)

        # ("Obey design rule constraints" used to live here. It never reached
        # the engine -- it only clamped these spin controls to the board's
        # minimums -- and is replaced by the Escalation choice below, which
        # is what actually bounds the router; the clamp now follows it.)
        param_scroll = wx.ScrolledWindow(panel, style=wx.VSCROLL)
        param_scroll.SetScrollRate(0, 10)
        param_inner = wx.BoxSizer(wx.VERTICAL)

        # Basic parameters grid
        param_grid = wx.FlexGridSizer(cols=2, hgap=10, vgap=5)
        param_grid.AddGrowableCol(1)
        self._add_basic_parameters(param_scroll, param_grid)
        param_inner.Add(param_grid, 0, wx.EXPAND | wx.ALL, 5)

        param_scroll.SetSizer(param_inner)
        param_box_sizer.Add(param_scroll, 1, wx.EXPAND)
        return param_box_sizer

    def _add_basic_parameters(self, parent, grid):
        """Add basic parameter controls to grid."""
        # Map control names to DRC minimum keys
        self._drc_min_keys = {
            'track_width': 'min_track_width',
            'clearance': 'min_clearance',
            'via_size': 'min_via_size',
            'via_drill': 'min_via_drill',
            'hole_to_hole_clearance': 'min_hole_to_hole',
            'board_edge_clearance': 'min_copper_edge_clearance',
        }
        params = [
            ('track_width', 'Track Width (mm):', defaults.TRACK_WIDTH, "Width of routed traces"),
            ('clearance', 'Min Clearance (mm):', defaults.CLEARANCE,
             "Copper clearance of the DEFAULT net class for this run (checked = this value, "
             "unchecked = the board's Default class). Nets in other classes keep their own "
             "class clearance, pairwise as KiCad's DRC grades them; tick 'Clearance ceiling' "
             "to cap every class at this value instead (the CLI's --clearance-ceiling)."),
            ('via_size', 'Via Size (mm):', defaults.VIA_SIZE,
             "Via outer diameter. Checked = every net's vias are this size; unchecked = each "
             "net draws its own net-class / .kicad_dru via size (the Default class for "
             "Default nets), routed through per-net via-legality maps."),
            ('via_drill', 'Via Drill (mm):', defaults.VIA_DRILL,
             "Via drill diameter; per net exactly like Via Size when unchecked."),
            ('hole_to_hole_clearance', 'Min Hole Clearance (mm):', defaults.HOLE_TO_HOLE_CLEARANCE, "Minimum spacing between via/pad drill holes"),
        ]
        # Each geometry floor is a "checkbox + spinctrl" row like the edge control
        # (#439): unchecked = default from the board (Default net-class for
        # track/clearance/via, board Constraint for the hole floor); checking the
        # box overrides with the typed value. #530: the CLEARANCE box sets the
        # Default class for the run (== CLI --clearance); capping every class is
        # the separate 'Clearance ceiling' box (== --clearance-ceiling).
        for name, label, default, tooltip in params:
            r = defaults.PARAM_RANGES[name]
            grid.Add(wx.StaticText(parent, label=label), 0, wx.ALIGN_CENTER_VERTICAL)
            row_sizer = wx.BoxSizer(wx.HORIZONTAL)
            chk = wx.CheckBox(parent, label="")
            chk.SetValue(False)
            chk.SetToolTip(
                "Override this value (unchecked = use the board's own value: "
                "Default net-class for track/clearance/via, board Constraint for hole).")
            chk.Bind(wx.EVT_CHECKBOX, self._on_param_override_check)
            ctrl = wx.SpinCtrlDouble(parent, min=r['min'], max=r['max'], initial=default, inc=r['inc'])
            ctrl.SetDigits(r['digits'])
            ctrl.SetToolTip(tooltip)
            ctrl.Bind(wx.EVT_SPINCTRLDOUBLE, lambda evt, n=name: self._on_drc_param_changed(evt, n))
            ctrl.Enable(False)
            setattr(self, name, ctrl)
            setattr(self, name + '_check', chk)
            row_sizer.Add(chk, 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
            row_sizer.Add(ctrl, 1, wx.EXPAND)
            grid.Add(row_sizer, 0, wx.EXPAND)

        # Fab tier (issue #237): the JLC manufacturing floor every tab routes/grades
        # DOWN toward. 'standard' (no extra cost) auto-escalates to 'advanced' (the
        # more-costly 0.25/0.15 small via etc.) WITH A WARNING when a fine-pitch
        # fan-out can't escape at the standard floor; 'advanced' is a hard floor. An
        # optional override file overlays the selected tier (only the keys it lists)
        # and disables escalation. One shared control read by every tab.
        # #530 (decision 2): the class CEILING. Checked (with Min Clearance),
        # every net class is capped at the Min Clearance value and the output
        # project's classes are clamped down to it -- the CLI's
        # --clearance-ceiling, which is what the Min Clearance override alone
        # used to mean (#439). Unchecked, Min Clearance is the Default class's
        # clearance for the run and the other classes are honoured, as KiCad does.
        grid.Add(wx.StaticText(parent, label="Clearance ceiling:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.clearance_ceiling_check = wx.CheckBox(
            parent, label="Cap every net class")
        self.clearance_ceiling_check.SetValue(False)
        self.clearance_ceiling_check.SetToolTip(
            "With the Min Clearance override: cap EVERY net class (Default included) "
            "at that value for the run and clamp the project's classes down to it -- "
            "the 'stock net classes are aspirational' workflow, the CLI's "
            "--clearance-ceiling. Unchecked (default), Min Clearance sets only the "
            "Default class and the other classes route at their own clearance, as "
            "KiCad's own router does. No effect unless Min Clearance is checked.")
        grid.Add(self.clearance_ceiling_check, 0, wx.EXPAND)

        grid.Add(wx.StaticText(parent, label="Fab Tier:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.fab_tier = wx.Choice(parent, choices=["standard", "advanced", "auto"])
        self.fab_tier.SetStringSelection(defaults.FAB_TIER)
        self.fab_tier.SetToolTip(
            "JLC fab capability floor. auto (the default) = the no-extra-cost standard "
            "floor, escalating to advanced (0.25/0.15 via etc., more costly; warned and "
            "counted in the run summary) when a fine-pitch fan-out, plane tap or "
            "last-resort via cannot fit; standard and advanced are HARD floors that "
            "never escalate. Same as the CLI --fab-tier.")
        self.fab_tier.Bind(wx.EVT_CHOICE, self._revalidate_fab_floors)
        grid.Add(self.fab_tier, 0, wx.EXPAND)

        # Escalation policy (#857/#842): how far below a REQUESTED size a failing
        # net may be retried. One shared control read by every tab, the same
        # as the CLI --escalation.
        grid.Add(wx.StaticText(parent, label="Escalation:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.escalation = wx.Choice(parent, choices=["off", "board", "fab"])
        self.escalation.SetStringSelection(defaults.ESCALATION)
        self.escalation.SetToolTip(
            "How far below a requested size a failing net may be retried. off: never "
            "-- sizes and clearances are exact, a net that cannot complete at them "
            "fails and is reported (a wide power/impedance net may still neck for at "
            f"most {defaults.PAD_ENTRY_NECK_MM:g} mm of path at a pad entry). board: "
            "down to the board's own declared floors "
            "(Board Setup > Constraints; an unset key falls back to the fab tier "
            "floor, an unset minimum clearance to the Default class). That is what "
            "KiCad's DRC accepts once 'Fix DRC settings after routing' lowers the "
            "Default class to the clearance used; with that box unticked the "
            "board's settings stay as they are, so clearance descents stop at the "
            "Default class (floored at the minimum clearance), what KiCad grades "
            "it at. fab (default): down to the fab tier floor, below the board's "
            "own minimums -- completion first. Every descent is counted in the run "
            "summary. Same as the CLI --escalation.")
        self.escalation.Bind(wx.EVT_CHOICE, self._on_escalation_changed)
        grid.Add(self.escalation, 0, wx.EXPAND)

        # Override file: a recent-files dropdown (favourites) + Browse... file picker.
        grid.Add(wx.StaticText(parent, label="Fab Overrides File:"), 0, wx.ALIGN_CENTER_VERTICAL)
        ovr_sizer = wx.BoxSizer(wx.HORIZONTAL)
        self.fab_overrides_path = wx.ComboBox(parent, choices=[], style=wx.CB_DROPDOWN)
        # Small min width so this row doesn't force the parameter grid's value
        # column wider than the spin controls (the ComboBox expands to fill whatever
        # width the column gives; the Browse button stays compact).
        self.fab_overrides_path.SetMinSize((60, -1))
        self.fab_overrides_path.SetToolTip(
            "Optional fab-floor override file (key=value lines, e.g. 'via_drill = 0.15') "
            "overlaying the selected tier; pick a recently-used file from the dropdown "
            "or Browse. Supplying one disables standard->advanced escalation. See the "
            "ready-to-copy template fab_overrides.example.txt in the repo root for the "
            "format and every key.")
        self.fab_overrides_path.Bind(wx.EVT_COMBOBOX, self._revalidate_fab_floors)
        ovr_sizer.Add(self.fab_overrides_path, 1, wx.EXPAND | wx.RIGHT, 4)
        self.fab_overrides_browse = wx.Button(parent, label="…", style=wx.BU_EXACTFIT)
        self.fab_overrides_browse.SetToolTip(
            "Browse for a fab-floor override file (template: fab_overrides.example.txt)")
        self.fab_overrides_browse.Bind(wx.EVT_BUTTON, self._on_browse_fab_overrides)
        ovr_sizer.Add(self.fab_overrides_browse, 0)
        grid.Add(ovr_sizer, 0, wx.EXPAND)

        # Edge clearance (checkbox + value)
        grid.Add(wx.StaticText(parent, label="Min Edge Clearance (mm):"), 0, wx.ALIGN_CENTER_VERTICAL)
        edge_sizer = wx.BoxSizer(wx.HORIZONTAL)
        self.edge_clearance_check = wx.CheckBox(parent, label="")
        self.edge_clearance_check.SetValue(False)
        self.edge_clearance_check.SetToolTip(
            "Enable custom edge clearance (unchecked = use the board's minimum "
            "copper-to-edge constraint when obeying design rules, else none)")
        self.edge_clearance_check.Bind(wx.EVT_CHECKBOX, self._on_edge_clearance_check)
        r = defaults.PARAM_RANGES['board_edge_clearance']
        self.board_edge_clearance = wx.SpinCtrlDouble(parent, min=r['min'], max=r['max'], initial=defaults.BOARD_EDGE_CLEARANCE, inc=r['inc'])
        self.board_edge_clearance.SetDigits(r['digits'])
        self.board_edge_clearance.Bind(wx.EVT_SPINCTRLDOUBLE, lambda evt: self._on_drc_param_changed(evt, 'board_edge_clearance'))
        self.board_edge_clearance.SetToolTip(
            "When disabled, the board's minimum copper-to-edge constraint is used "
            "(if obeying design rules)")
        self.board_edge_clearance.Enable(False)
        edge_sizer.Add(self.edge_clearance_check, 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        edge_sizer.Add(self.board_edge_clearance, 1, wx.EXPAND)
        grid.Add(edge_sizer, 0, wx.EXPAND)

        # Grid step
        r = defaults.PARAM_RANGES['grid_step']
        grid.Add(wx.StaticText(parent, label="Grid Step (mm):"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.grid_step = wx.SpinCtrlDouble(parent, min=r['min'], max=r['max'], initial=defaults.GRID_STEP, inc=r['inc'])
        self.grid_step.SetDigits(r['digits'])
        self.grid_step.SetToolTip("Routing grid resolution (smaller = finer routing, slower)")
        grid.Add(self.grid_step, 0, wx.EXPAND)

        # Via cost (integer)
        r = defaults.PARAM_RANGES['via_cost']
        grid.Add(wx.StaticText(parent, label="Via Cost:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.via_cost = wx.SpinCtrl(parent, min=r['min'], max=r['max'], initial=defaults.VIA_COST)
        self.via_cost.SetToolTip("Cost penalty for adding vias (higher = fewer layer changes)")
        grid.Add(self.via_cost, 0, wx.EXPAND)

        # Max rip-up count
        r = defaults.PARAM_RANGES['max_ripup']
        grid.Add(wx.StaticText(parent, label="Max Rip-up:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.max_ripup = wx.SpinCtrl(parent, min=r['min'], max=r['max'], initial=defaults.MAX_RIPUP)
        self.max_ripup.SetToolTip("Maximum number of nets to rip up and reroute when blocked")
        grid.Add(self.max_ripup, 0, wx.EXPAND)

        # Rip-up abandon metric (#85 arbitration; docs/rip-up-reroute.md)
        grid.Add(wx.StaticText(parent, label="Rip-up Abandon Metric:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.ripup_abandon_metric = wx.Choice(
            parent, choices=list(defaults.RIPUP_ABANDON_METRIC_CHOICES))
        self.ripup_abandon_metric.SetStringSelection(defaults.RIPUP_ABANDON_METRIC)
        self.ripup_abandon_metric.SetToolTip(
            "How a multipoint tap rip-up decides between keeping the retry and "
            "abandoning it: stranded (default; count only fully-lost victims), "
            "total-pads / complete-nets (whole rip-tree totals), congestion / "
            "history / weighted (boxed-in and hard-to-route pads count more), "
            "probe / weighted-probe (discount pads unroutable either way)")
        grid.Add(self.ripup_abandon_metric, 0, wx.EXPAND)

        # Rip-up blocker SELECTION algorithm (#424 audit)
        grid.Add(wx.StaticText(parent, label="Rip-up Blocker Select:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.ripup_blocker_select = wx.Choice(
            parent, choices=list(defaults.RIPUP_BLOCKER_SELECT_CHOICES))
        self.ripup_blocker_select.SetStringSelection(defaults.RIPUP_BLOCKER_SELECT)
        self.ripup_blocker_select.SetToolTip(
            "Which net the rip-up ladder targets first: count (default; "
            "historical weighted cell count), near-target (endpoint-proximity "
            "first -- the true last-mile blocker hugs the failing pad but has "
            "few cells), bidir (boost nets blocking BOTH search directions), "
            "mincut (soft-cost probe on a map clone reads the actual crossing "
            "set: the true joint cut; falls back to count when the wall is "
            "static copper)")
        grid.Add(self.ripup_blocker_select, 0, wx.EXPAND)

    def _ceiling_on(self):
        """True when Min Clearance is a CEILING over every net class (#439):
        both the Min Clearance override and the class-ceiling box are checked."""
        cc = getattr(self, 'clearance_ceiling_check', None)
        mc = getattr(self, 'clearance_check', None)
        return bool(cc is not None and cc.GetValue() and mc is not None and mc.GetValue())

    def _pinned_override(self):
        """The Min Clearance override as a ceiling: the RAW value (#768), never
        `_effective_clearance()`, which is min(Default class, override) -- pinned
        up to the physical fab floor, as the CLIs pin theirs (#1691, #1699). A plan
        sets the control without the event that pins it as it is typed."""
        val = self.clearance.GetValue()
        floored = self._fab_floored('clearance', val)
        if floored != val and (val, floored) != getattr(self, '_ceiling_pin_said', None):
            self._ceiling_pin_said = (val, floored)
            from fab_tiers import fab_floor_pin_warning
            note_for_the_log(fab_floor_pin_warning(
                'clearance_ceiling' if self._ceiling_on() else 'clearance', val, floored))
        return floored

    def _class_ceiling(self):
        """The ceiling every net class is capped at, or None with the box
        unchecked (`_pinned_override`)."""
        return self._pinned_override() if self._ceiling_on() else None

    def _escalation_policy(self):
        """The Escalation choice as the engine's policy string."""
        ctrl = getattr(self, 'escalation', None)
        if ctrl is None:
            return defaults.ESCALATION
        return ctrl.GetString(ctrl.GetSelection()) or defaults.ESCALATION

    def _board_thickness(self):
        """The live board's thickness in mm (BoardInfo.board_thickness), for
        the drill aspect-ratio floor (#502); None when unknown."""
        return getattr(getattr(getattr(self, 'pcb_data', None), 'board_info', None),
                       'board_thickness', None)

    def _board_hole_clearance(self):
        """The board's copper-to-hole clearance in mm (#1914), for the
        descent ladder's preferred via ring: ``fab_tiers.board_hole_clearance``
        on this dialog's PCBData -- the resolver the CLI's set_policy_from_args
        uses, reading the live board's declared rule (its records' origin
        too), else the board file's project, else KiCad's factory 0.25. None
        without a PCBData, so the front installs nothing."""
        pcb_data = getattr(self, 'pcb_data', None)
        if pcb_data is None:
            return None
        try:
            from fab_tiers import board_hole_clearance
            return board_hole_clearance(pcb_data)
        except Exception:                                       # noqa: BLE001
            return None

    def _board_floor_dict(self):
        """The live board's Board Setup minimums in fab_tiers FLOOR_KEYS
        vocabulary (only keys declared > 0), for --escalation board."""
        mins = _get_board_minimum_constraints() or {}
        out = {}
        for src, key in (('min_clearance', 'clearance'),
                         ('min_track_width', 'track_width'),
                         ('min_via_size', 'via_diameter'),
                         ('min_via_drill', 'via_drill'),
                         ('min_hole_to_hole', 'hole_to_hole'),
                         ('min_copper_edge_clearance', 'board_edge')):
            v = mins.get(src)
            if isinstance(v, (int, float)) and v > 1e-9:
                out[key] = float(v)
        # #1579: the annular ring, which every descent now holds round its
        # drill (fab_tiers._apply_board_floors), read as the CLI reads
        # min_via_annular_width: the ring the board DECLARES while the
        # writeback runs, and with it off what KiCad grades the unchanged
        # project at -- the declared value, KiCad's factory one where nothing
        # declared it (#1287, graded_board_floors). IPC: off the sibling
        # .kicad_pro, as fab_tiers.set_policy_from_args reads it -- kipy has
        # no live design-settings read.
        try:
            import json
            from kicad_ipc_adapter import get_board_full_path
            from fab_tiers import KICAD_FACTORY_RULES
            _bf = get_board_full_path()
            _rules = {}
            if _bf:
                _pro = os.path.splitext(_bf)[0] + '.kicad_pro'
                if os.path.isfile(_pro):
                    with open(_pro, encoding='utf-8') as f:
                        _rules = ((json.load(f).get('board') or {})
                                  .get('design_settings') or {}).get('rules') or {}
            _fix = getattr(self, 'fix_drc_check', None)
            _writeback = bool(_fix.GetValue()) if _fix is not None else True
            _ring = _rules.get('min_via_annular_width')
            if not isinstance(_ring, (int, float)) or isinstance(_ring, bool):
                _ring = (None if _writeback
                         else KICAD_FACTORY_RULES.get('min_via_annular_width'))
            if _ring is not None and _ring > 1e-9:
                out['annular'] = round(float(_ring), 6)
        except Exception:
            pass
        if 'clearance' in out:
            # #1369: a min_clearance the writeback capped at a pad clearance
            # override is not a board minimum; the board's records say what
            # is (fab_tiers.board_declared_min_clearance, as the CLI reads it).
            try:
                import tool_records
                from fab_tiers import board_declared_min_clearance
                from kicad_ipc_adapter import get_board_full_path
                _bf = get_board_full_path()
                if _bf:
                    out['clearance'] = float(board_declared_min_clearance(
                        out['clearance'], tool_records.effective_namespace(_bf)))
            except Exception:
                pass
        if 'clearance' not in out:
            # #1160: an unset Board Setup minimum leaves the Default class as
            # the clearance every Default net is graded at -- the CLI's
            # fab_tiers.board_floors_from_rules fallback.
            v = self._default_class_clearance()
            if v is not None:
                out['clearance'] = v
        return out

    def _default_class_clearance(self):
        """The live board's Default net class clearance (mm), or None. With
        "Fix DRC settings after routing" unticked nothing lowers it, so it is
        what KiCad grades a Default net at, and --escalation board must not
        descend below it (#1262, fab_tiers.board_policy_floors)."""
        # IPC: per-class values live on pcb_data (kipy exposes none).
        v = (_get_netclass_parameters('Default', getattr(self, 'pcb_data', None))
             or {}).get('clearance')
        return float(v) if isinstance(v, (int, float)) and v > 1e-9 else None

    def _on_escalation_changed(self, event):
        """Escalation choice changed: under off/board the typed sizes are
        clamped to the board's minimums (they would be floored there anyway)."""
        if self._escalation_policy() != 'fab':
            self._apply_board_minimums_to_controls()
        if event is not None:
            event.Skip()

    def _fab_floored(self, ctrl_name, val, laser=False):
        """Pin ``val`` UP to the physical fab floor for ``ctrl_name`` (the fab
        can't make sub-floor geometry) -- parity with the CLI's enforce_fab_floors:
        the advanced rung, or the fab-overrides file. Idempotent for a control
        value that was already fab-floored interactively. ``laser``: the value
        is a laser-drilled micro via's (#1842), which that floor does not bind."""
        floor = self._fab_floor_for_ctrl(ctrl_name, laser=laser)
        if floor is not None and val is not None and val < floor:
            return floor
        return val

    def _effective_board_edge_clearance(self):
        """Board-edge clearance to route with. UNCHECKED: the board's own
        min_copper_edge_clearance constraint (parity with the CLI, which uses it
        when --board-edge-clearance is omitted). CHECKED: the entered override
        value, honored as given -- identical to the other basic-tab overrides
        (_effective_geometry_floor): the shared Obey-DRC interactive validation
        (_on_drc_param_changed / _apply_board_minimums_to_controls, keyed via
        _drc_min_keys['board_edge_clearance']) already clamps the control up to the
        board minimum while Obey-DRC is on, so no redundant route-time re-clamp is
        needed here (edge was the only param that carried one). Pinned UP to the
        fab copper-to-edge floor either way."""
        if self.edge_clearance_check.GetValue():
            val = self.board_edge_clearance.GetValue()
        else:
            val = (_get_board_minimum_constraints() or {}).get('min_copper_edge_clearance') or 0.0
        return self._fab_floored('board_edge_clearance', val)

    def _effective_plane_edge_clearance(self):
        """Plane-zone edge inset (mirrors route_planes.py / repair_planes.py):
        the board's DECLARED copper-edge rule if it has one, else PLANE_EDGE_CLEARANCE
        (0.5 -- plane pours want more edge margin than signal traces); pinned up to the
        fab copper-to-edge floor. NOT the signal _effective_board_edge_clearance, which
        fab-floors a no-edge-rule board's 0 up to 0.2 and loses the 'declared vs not'
        distinction (that collapsed the GUI plane inset to 0.2 while the CLI held 0.5).
        The override box outranks both, as `--board-edge-clearance` does there."""
        if self.edge_clearance_check.GetValue():
            val = self.board_edge_clearance.GetValue()
        else:
            rule = (_get_board_minimum_constraints() or {}).get('min_copper_edge_clearance')
            val = rule if (rule and rule > 1e-9) else defaults.PLANE_EDGE_CLEARANCE
        return self._fab_floored('board_edge_clearance', val)


    def _effective_geometry_floor(self, name, laser=False):
        """Geometry floor to route/grade with (#439 parity with the CLI):
        the dedicated control when its override checkbox is checked; otherwise
        the board's own value -- Default net-class for track/clearance/via,
        board Constraint for the hole floor. Clearance falls back to the shared
        CLI default only when absent; other unavailable values use the control.
        Every result is pinned UP to the fab floor."""
        return self._fab_floored(name, self._requested_geometry(name),
                                 laser=laser)

    def _requested_geometry(self, name):
        """The value `_effective_geometry_floor` floors: what the run ASKS
        for, before the fab floor pins it -- the CLI's argument after its
        omitted value is filled from the board, and before
        ``enforce_fab_floors``. The via pair needs it unfloored to know
        whether the floor pinned it (`_effective_via_size`)."""
        if getattr(self, name + '_check').GetValue():
            val = getattr(self, name).GetValue()
            # #530 (decision 2): the Min Clearance override is the DEFAULT
            # class's clearance for this run, exactly like the CLI's --clearance
            # -- it may sit above OR below the board's Default class. Capping
            # every class is the separate "ceiling" checkbox (--clearance-ceiling).
            #
            # IPC: `pcb_data` is REQUIRED here. kipy's BoardDesignRules exposes
            # board-wide minimums only, so `_get_netclass_parameters` reads the
            # per-class values off `pcb_data.netclass_params` and returns None
            # for a None pcb_data -- main's `_get_netclass_parameters('Default')`
            # would resolve nothing on this front and silently skip the cap.
            if name == 'clearance' and self._ceiling_on():
                dflt = (_get_netclass_parameters('Default', self.pcb_data) or {}).get('clearance')
                if dflt is not None and val > dflt:
                    val = dflt
        else:
            if name == 'hole_to_hole_clearance':
                constraints = _get_board_minimum_constraints() or {}
                board_val = constraints.get('min_hole_to_hole')
            else:
                netclass = _get_netclass_parameters('Default', self.pcb_data) or {}
                board_val = netclass.get(name)
            # #966: the routing CLIs retain a declared zero Default clearance
            # as the base, then enforce_fab_floors pins it to the selected fab
            # capability. Do not replace it with the unchecked control's value.
            # An ABSENT class value uses the same constant as those CLIs; a
            # stale control from an earlier override must not supply a default.
            if name == 'clearance':
                return self._board_clearance()
            # A declared 0 is UNSET for the other geometry controls. KiCad writes 0 into
            # these fields for "not configured". In particular, the CLI hole
            # resolver (resolve_cli_floor) substitutes its fixed default.
            #
            # Masked in the default tier, because _fab_floored then pins a 0.0
            # up to the 0.2 fab hole-to-hole floor and the CLI lands on 0.2
            # too. NOT masked once the fab floor moves: with a --fab-overrides
            # declaring hole_to_hole 0.10 (fab_floor_ladder collapses to that
            # one hard rung, and the GUI reaches it through the fab_tier /
            # fab_overrides_path controls), a board declaring 0.0 resolved to
            # GUI 0.1 against CLI 0.2 -- the GUI drilling twice as close as the
            # CLI on the same board and the same settings.
            if board_val is not None and board_val <= 0:
                board_val = None
            val = board_val if board_val is not None else getattr(self, name).GetValue()
        return val

    def _board_clearance(self):
        """The clearance a run naming none starts from, as the routing CLIs
        resolve it: the board's Default class, else the shared fallback."""
        # IPC: per-class values live on pcb_data (kipy exposes none), so the
        # lookup without it would always fall back.
        board_val = (_get_netclass_parameters('Default', getattr(self, 'pcb_data', None))
                     or {}).get('clearance')
        return board_val if board_val is not None else defaults.CLEARANCE

    def _effective_track_width(self):
        return self._effective_geometry_floor('track_width')

    def _effective_clearance(self):
        return self._effective_geometry_floor('clearance')

    def _same_net_pad_clearance_value(self):
        """#581: the Basic tab's via-in-pad policy as the engines' scalar --
        -1.0 while 'Allow via-in-pad' is checked (the default, pre-#581
        behavior), else the spin's clearance (> 0 keeps every placed via off
        same-net SMD pads). Shared by ALL step tabs."""
        if self.via_in_pad_check.GetValue():
            return -1.0
        return self.same_net_pad_clearance.GetValue()

    def _effective_via_size(self, laser=False):
        """The via size to route with: the asked pair (the override controls,
        else the board's Default net class, `_requested_geometry`) through
        ``fab_tiers.resolve_via_pair``, the rule the CLIs' enforce_fab_floors
        calls -- each value pinned at the physical fab floor, the size grown
        to keep the floor's annular ring (#1433), and, once a value is
        pinned, the board's declared ring too (#2113, `_board_via_ring`),
        capped at the pair's own ring when both override boxes are checked
        (an explicit pair, as both flags are on the CLI).
        A board-derived pair or a single override goes through it as the CLI's
        does: an omitted --via-size / --via-drill is filled from the class
        before the floor is enforced. ``laser`` (the route tab's via span is
        a laser-drilled micro via's, `_via_span_laser`): neither the floor
        nor the ring pins it, as route.py's main passes enforce_fab_floors no
        via for one (#1842)."""
        if laser:
            return self._effective_geometry_floor('via_size', laser=True)
        from fab_tiers import resolve_via_pair, parse_fab_overrides, via_ring_pin_warning
        ncu = len(self.pcb_data.board_info.copper_layers) or 2
        tier = self.fab_tier.GetString(self.fab_tier.GetSelection())
        path = self.fab_overrides_path.GetValue().strip()
        ovr = parse_fab_overrides(path) if path and os.path.isfile(path) else {}
        asked_size = self._requested_geometry('via_size')
        asked_drill = self._requested_geometry('via_drill')
        board_ring = self._board_via_ring()
        pair = resolve_via_pair(
            asked_size, asked_drill, ncu, tier, ovr,
            board_ring=board_ring,
            thickness=self._board_thickness(),
            # the CLI's explicit pair: both --via-size and --via-drill
            explicit=(self.via_size_check.GetValue()
                      and self.via_drill_check.GetValue()))
        # Say a grown via in the run's log, as the CLIs' enforce_fab_floors
        # does, once per pair drawn.
        line = (via_ring_pin_warning(self._fab_floored('via_size', asked_size),
                                     pair.drill, pair, board_ring)
                if asked_size is not None and asked_drill is not None else None)
        if line and (asked_size, asked_drill, pair.size) != getattr(self, '_via_pin_said', None):
            self._via_pin_said = (asked_size, asked_drill, pair.size)
            note_for_the_log(line)
        return pair.size

    def _board_via_ring(self):
        """The board ring the CLIs' enforce_fab_floors holds a pinned via to:
        the ``annular`` of the floors set_policy_from_args installs -- the
        ring the project DECLARES, or, only under ``board`` with the
        writeback off, what KiCad grades the unchanged project at
        (board_policy_floors). `_board_floor_dict` reads the graded ring
        whenever the writeback is off, for the descents and the Board Setup
        disclosure (#1579, #1775), so under any other policy a ring nothing
        declared is left out here."""
        ring = self._board_floor_dict().get('annular')
        fix = getattr(self, 'fix_drc_check', None)
        if ring is None or self._escalation_policy() == 'board' \
                or fix is None or fix.GetValue():
            return ring
        # IPC: "declared" is what the sibling .kicad_pro says (project_rules),
        # the file every writer of this front writes -- kipy has no live
        # design-settings read, so main's live_declared_rules has no twin to
        # ask, and _board_floor_dict reads the ring off the same file.
        try:
            from kicad_ipc_adapter import get_board_full_path
            from fix_kicad_drc_settings import project_rules
            _bf = get_board_full_path()
            declared = project_rules(_bf) if _bf else {}
        except Exception:                                       # noqa: BLE001
            return ring
        return ring if 'min_via_annular_width' in declared else None

    def _effective_via_drill(self, laser=False):
        return self._effective_geometry_floor('via_drill', laser=laser)

    def _via_span_laser(self):
        """Is the route tab's Via Span a laser-drilled micro via's (#1842)?
        The same `via_span.laser_drilled` route.py's main reads for
        --via-span / --via-span-type, so both fronts leave the same via
        unpinned by the mechanical fab floor."""
        try:
            from via_span import laser_drilled
            names = self.via_span.GetValue().replace(',', ' ').split()
            kind = self.via_span_type.GetStringSelection()
            return laser_drilled(self.pcb_data.board_info.copper_layers, names or None,
                                 kind if kind in ('micro', 'blind', 'buried') else None)
        except Exception:                                      # noqa: BLE001
            return False

    def _effective_hole_to_hole_clearance(self):
        return self._effective_geometry_floor('hole_to_hole_clearance')

    def _on_drc_param_changed(self, event, ctrl_name):
        """Validate parameter change against DRC minimums."""
        # Guard against re-entrancy: correcting the value below triggers another
        # EVT_SPINCTRLDOUBLE, and showing a modal dialog inside the handler steals
        # focus from the spin control which fires yet another event. Without this
        # guard the warning dialog reappears endlessly and the UI deadlocks (#30).
        if getattr(self, '_drc_validating', False):
            return

        # Fab floor (issue #237): independent of the DRC-obey toggle, a track /
        # clearance / via / drill / hole value can never go below what the fab can
        # make for the active tier. Pin to the floor and warn, don't route sub-fab.
        floor = self._fab_floor_for_ctrl(ctrl_name)
        ctrl = getattr(self, ctrl_name, None)
        if floor is not None and ctrl is not None and ctrl.GetValue() < floor - 1e-9:
            self._drc_validating = True
            try:
                ctrl.SetValue(floor)
            finally:
                self._drc_validating = False
            label = ctrl_name.replace('_', ' ').title()
            wx.CallAfter(
                wx.MessageBox,
                f"{label} cannot go below the fab floor {floor:.4f} mm for the "
                f"selected fab tier; pinned to it. Use a Fab Overrides file to "
                f"declare a smaller fab capability.",
                "Fab Floor", wx.OK | wx.ICON_WARNING)
            return

        if self._escalation_policy() == 'fab':
            event.Skip()
            return

        minimums = _get_board_minimum_constraints()
        if minimums is None:
            event.Skip()
            return

        min_key = self._drc_min_keys.get(ctrl_name)
        if not min_key or min_key not in minimums:
            event.Skip()
            return

        ctrl = getattr(self, ctrl_name, None)
        if ctrl is None:
            event.Skip()
            return

        minimum = minimums[min_key]
        current = ctrl.GetValue()

        if current < minimum:
            # Correct the value first (suppressing the nested validation event),
            # then show the warning deferred so no modal dialog runs inside this
            # handler. By the time it shows, the value is already valid.
            self._drc_validating = True
            try:
                ctrl.SetValue(minimum)
            finally:
                self._drc_validating = False
            label = ctrl_name.replace('_', ' ').title()
            wx.CallAfter(
                wx.MessageBox,
                f"{label} cannot be less than {minimum:.3f} mm\n"
                f"(Board minimum from Design Rules)",
                "Design Rule Constraint",
                wx.OK | wx.ICON_WARNING
            )
        else:
            event.Skip()

    def _apply_board_minimums_to_controls(self):
        """Apply board-level minimum constraints to control values.

        Called when dialog opens, before values are displayed to user.
        Silently adjusts values to meet board minimums.
        """
        if self._escalation_policy() == 'fab':
            return

        minimums = _get_board_minimum_constraints()
        if minimums is None:
            return

        # Map control names to minimum keys
        checks = [
            ('track_width', 'min_track_width'),
            ('clearance', 'min_clearance'),
            ('via_size', 'min_via_size'),
            ('via_drill', 'min_via_drill'),
            ('hole_to_hole_clearance', 'min_hole_to_hole'),
            ('board_edge_clearance', 'min_copper_edge_clearance'),
        ]

        for ctrl_name, min_key in checks:
            ctrl = getattr(self, ctrl_name, None)
            if ctrl and minimums.get(min_key):
                current = ctrl.GetValue()
                minimum = minimums[min_key]
                if current < minimum:
                    ctrl.SetValue(minimum)

    def _add_advanced_parameters(self, parent, grid):
        """Add advanced parameter controls to grid."""
        # Impedance routing (checkbox + value)
        grid.Add(wx.StaticText(parent, label="Impedance:"), 0, wx.ALIGN_CENTER_VERTICAL)
        impedance_sizer = wx.BoxSizer(wx.HORIZONTAL)
        self.impedance_check = wx.CheckBox(parent, label="")
        self.impedance_check.SetValue(False)
        self.impedance_check.SetToolTip("Use impedance-based track width (overrides Track Width)")
        r = defaults.PARAM_RANGES['impedance']
        self.impedance_value = wx.SpinCtrl(parent, min=r['min'], max=r['max'], initial=defaults.IMPEDANCE_DEFAULT)
        self.impedance_value.SetToolTip("Target impedance in ohms")
        impedance_sizer.Add(self.impedance_check, 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        impedance_sizer.Add(self.impedance_value, 1, wx.EXPAND)
        impedance_sizer.Add(wx.StaticText(parent, label="\u03A9"), 0, wx.ALIGN_CENTER_VERTICAL | wx.LEFT, 3)
        # #1630: named after the engine param, so a plan step reaches it
        self.impedance_declare_only = wx.CheckBox(parent, label="declare only")
        self.impedance_declare_only.SetValue(False)
        self.impedance_declare_only.SetToolTip(
            "#1630: with Impedance ticked, RECORD the target ohms for these nets and "
            "change nothing else -- they route at the project's own widths, as "
            "without Impedance, and check_impedance.py grades the copper against "
            "the ohms. For a net class the project sized itself; a later step never "
            "recomputes widths from the record. (CLI: --impedance-declare-only)")
        impedance_sizer.Add(self.impedance_declare_only, 0, wx.ALIGN_CENTER_VERTICAL | wx.LEFT, 8)
        grid.Add(impedance_sizer, 0, wx.EXPAND)

        # Integer parameters
        int_params = [
            ('max_iterations', 'Max Iterations:', defaults.MAX_ITERATIONS, "Maximum A* iterations per net before giving up"),
            ('max_probe_iterations', 'Probe Iterations:', defaults.MAX_PROBE_ITERATIONS, "Iterations for quick probe routing attempts"),
            ('turn_cost', 'Turn Cost:', defaults.TURN_COST, "Penalty for 90-degree turns (encourages straighter routes)"),
            ('direction_preference_cost', 'Dir. Pref. Cost:', defaults.DIRECTION_PREFERENCE_COST, "Penalty for routing against layer's preferred direction"),
        ]
        for name, label, default, tooltip in int_params:
            r = defaults.PARAM_RANGES[name]
            grid.Add(wx.StaticText(parent, label=label), 0, wx.ALIGN_CENTER_VERTICAL)
            ctrl = wx.SpinCtrl(parent, min=r['min'], max=r['max'], initial=default)
            ctrl.SetToolTip(tooltip)
            setattr(self, name, ctrl)
            grid.Add(ctrl, 0, wx.EXPAND)

        # Heuristic weight
        r = defaults.PARAM_RANGES['heuristic_weight']
        grid.Add(wx.StaticText(parent, label="Heuristic Weight:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.heuristic_weight = wx.SpinCtrlDouble(parent, min=r['min'], max=r['max'], initial=defaults.HEURISTIC_WEIGHT, inc=r['inc'])
        self.heuristic_weight.SetDigits(r['digits'])
        self.heuristic_weight.SetToolTip("A* heuristic weight (higher = faster but less optimal routes)")
        grid.Add(self.heuristic_weight, 0, wx.EXPAND)

        # Proximity heuristic factor
        r = defaults.PARAM_RANGES['proximity_heuristic_factor']
        grid.Add(wx.StaticText(parent, label="Prox. Heuristic Factor:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.proximity_heuristic_factor = wx.SpinCtrlDouble(parent, min=r['min'], max=r['max'], initial=defaults.PROXIMITY_HEURISTIC_FACTOR, inc=r['inc'])
        self.proximity_heuristic_factor.SetDigits(r['digits'])
        self.proximity_heuristic_factor.SetToolTip("Factor for proximity-aware A* heuristic (0 = disabled)")
        grid.Add(self.proximity_heuristic_factor, 0, wx.EXPAND)

        # Float parameters
        float_params = [
            ('bga_proximity_radius', 'BGA Proximity (mm):', defaults.BGA_PROXIMITY_RADIUS, "Radius around BGA pads to apply extra cost"),
            ('bga_proximity_cost', 'BGA Prox. Cost:', defaults.BGA_PROXIMITY_COST, "Cost multiplier for routing near BGA pads"),
            ('stub_proximity_radius', 'Stub Proximity (mm):', defaults.STUB_PROXIMITY_RADIUS, "Radius around stubs to apply extra cost"),
            ('stub_proximity_cost', 'Stub Prox. Cost:', defaults.STUB_PROXIMITY_COST, "Cost for routing near stubs of other nets"),
            ('neckdown_length', 'Neck-down (mm):', defaults.NECKDOWN_LENGTH, "Length of the pad-entry zone when a wide power route is necked down (issue #72): there the track takes the power width capped at the pad's short side where it fits, the default width only where it does not (#1318)"),
            ('neckdown_taper_length', 'Neck Taper (mm):', defaults.NECKDOWN_TAPER_LENGTH, "Length of the stepped narrow-to-wide width taper on necked routes (0 = abrupt)"),
            ('coplanar_gap', 'Coplanar Gap (mm):', defaults.COPLANAR_GAP, "#486: declare that impedance-controlled traces run through a same-layer ground pour this far away (edge to edge). >0 uses the coplanar-waveguide-over-ground model instead of microstrip -- a NARROWER trace for the same ohms. Pour the plane layers with a MATCHING zone clearance, then verify with check_impedance.py. 0 = plain microstrip."),
            ('via_proximity_cost', 'Via Prox. Multiplier:', defaults.VIA_PROXIMITY_COST, "Via cost multiplier in stub/BGA proximity zones (0 = no extra cost)"),
            ('track_proximity_distance', 'Track Prox. (mm):', defaults.TRACK_PROXIMITY_DISTANCE, "Distance to detect parallel tracks for bunching avoidance"),
            ('track_proximity_cost', 'Track Prox. Cost:', defaults.TRACK_PROXIMITY_COST, "Cost for routing parallel to existing tracks"),
            ('keep_away_free', 'Keep-away Free (mm):', defaults.KEEP_AWAY_FREE, "#1146: within this distance of the routed net's own pads the keep-away band is not priced, so a pin can leave a package whose other pins belong to the other group"),
            ('keep_away_cost', 'Keep-away Cost:', defaults.KEEP_AWAY_COST, "#1146: cost per cell inside a keep-away band, mm equivalent like the other proximity costs (0 = measure and report only)"),
            ('vertical_attraction_radius', 'Vert. Attract (mm):', defaults.VERTICAL_ATTRACTION_RADIUS, "Radius for cross-layer track stacking: attracts the route toward ANY net's tracks on other layers (net-agnostic)"),
            ('vertical_attraction_cost', 'Vert. Attract Cost:', defaults.VERTICAL_ATTRACTION_COST, "Bonus for routing in the vertical shadow of other layers' tracks (0 = off; net-agnostic corridor stacking)"),
            ('ripped_route_avoidance_radius', 'Rip Avoid (mm):', defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS, "Radius of the corridor a ripped net's former route reserves for its reroute"),
            ('ripped_route_avoidance_cost', 'Rip Avoid Cost:', defaults.RIPPED_ROUTE_AVOIDANCE_COST, "Cost other nets pay to cross a ripped net's former corridor, reserving it for that net's reroute (the ripped net itself never pays it)"),
            ('routing_clearance_margin', 'Pair Via Margin:', defaults.ROUTING_CLEARANCE_MARGIN, "Diff pairs only: multiplier on the track-to-via distance that sets the P/N via offset (1.0 = minimum DRC). Single-ended tracks and vias ignore it"),
        ]
        for name, label, default, tooltip in float_params:
            if name == 'keep_away_free':
                # #1146: the keep-away rules themselves (route.py --keep-away),
                # one line, ahead of their free radius and cost.
                grid.Add(wx.StaticText(parent, label="Keep-away:"), 0, wx.ALIGN_CENTER_VERTICAL)
                self.keep_away = wx.TextCtrl(parent)
                self.keep_away.SetToolTip(
                    "#1146: soft keep-away between two net groups, rules "
                    "AGGRESSOR:VICTIM:GAP separated by spaces, e.g. "
                    "'CLK*,/I2C_*:/AUDIO_*:0.5 class=Digital:class=Audio:0.3'. Each "
                    "side is comma-separated net patterns as in the net filter and/or "
                    "net classes as class=NAME. Applies to the Route and Differential "
                    "tabs. While a net "
                    "of one side routes, cells closer than GAP mm (edge to edge, same "
                    "layer) to the other side's copper -- pads, tracks, vias and "
                    "pours (a pour's band from its zone outline) -- cost Keep-away "
                    "Cost; AGGRESSOR:VICTIM:GAP:adjacent also prices the other side's "
                    "copper on the copper layers next to the routed one, in plan "
                    "view. Nets of "
                    "one side route against each other at the normal clearance. The "
                    "log reports per net the length left inside a band. Empty = off.")
                grid.Add(self.keep_away, 0, wx.EXPAND)
                # route.py --net-priority, named after the engine param.
                grid.Add(wx.StaticText(parent, label="Net Priority:"), 0,
                         wx.ALIGN_CENTER_VERTICAL)
                self.net_priority = wx.TextCtrl(parent)
                self.net_priority.SetToolTip(
                    "Per-net routing priority, NET_GLOB:N specs separated by "
                    "spaces, e.g. 'CLK*:10 USB_*:5' (default 0; a net several "
                    "globs match takes the highest). A higher N routes earlier "
                    "and is ripped later; rip-up stays on for every net. "
                    "Empty = off. (--net-priority)")
                grid.Add(self.net_priority, 0, wx.EXPAND)
                # route.py / route_diff.py / route_planes.py --net-clearances
                # FILE, named after the plan param: an explicit per-net
                # clearance map that replaces the one the Route, Differential
                # and Planes tabs build from the board's net classes.
                grid.Add(wx.StaticText(parent, label="Net Clearances File:"), 0,
                         wx.ALIGN_CENTER_VERTICAL)
                ncl_sizer = wx.BoxSizer(wx.HORIZONTAL)
                self.net_clearances_path = wx.TextCtrl(parent)
                self.net_clearances_path.SetMinSize((60, -1))
                self.net_clearances_path.SetToolTip(
                    "Optional JSON file mapping net name -> clearance in mm, "
                    "e.g. {\"/USB_D+\": 0.12, \"/USB_D-\": 0.12} (route.py / "
                    "route_diff.py / route_planes.py --net-clearances). When "
                    "set it REPLACES the per-net clearances the Route, "
                    "Differential and Planes tabs read from the board's net "
                    "classes, used as given (no class, no "
                    "ceiling); a net it does not name routes at the run's "
                    "clearance. Empty = from the net classes.")
                ncl_sizer.Add(self.net_clearances_path, 1, wx.EXPAND | wx.RIGHT, 4)
                self.net_clearances_browse = wx.Button(parent, label="…",
                                                       style=wx.BU_EXACTFIT)
                self.net_clearances_browse.SetToolTip(
                    "Browse for a per-net clearance JSON file")
                self.net_clearances_browse.Bind(wx.EVT_BUTTON,
                                                self._on_browse_net_clearances)
                ncl_sizer.Add(self.net_clearances_browse, 0)
                grid.Add(ncl_sizer, 0, wx.EXPAND)
            r = defaults.PARAM_RANGES[name]
            grid.Add(wx.StaticText(parent, label=label), 0, wx.ALIGN_CENTER_VERTICAL)
            ctrl = wx.SpinCtrlDouble(parent, min=r['min'], max=r['max'], initial=default, inc=r['inc'])
            ctrl.SetDigits(r['digits'])
            ctrl.SetToolTip(tooltip)
            setattr(self, name, ctrl)
            grid.Add(ctrl, 0, wx.EXPAND)

        # Ordering strategy
        grid.Add(wx.StaticText(parent, label="Ordering Strategy:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.ordering_strategy = wx.Choice(parent, choices=["mps", "inside_out", "original"])
        self.ordering_strategy.SetSelection(0)
        self.ordering_strategy.SetToolTip("Net ordering strategy: mps (minimum planar subset), "
                                          "inside_out, or original order")
        grid.Add(self.ordering_strategy, 0, wx.EXPAND)

        # Direction dropdown
        grid.Add(wx.StaticText(parent, label="Routing Direction:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.direction_choice = wx.Choice(parent, choices=["Auto", "Forward", "Backward"])
        self.direction_choice.SetSelection(0)
        self.direction_choice.SetToolTip("Direction search order for each net route")
        grid.Add(self.direction_choice, 0, wx.EXPAND)

    def _create_layers_panel(self, panel):
        """Create the layers selection panel."""
        layer_box = wx.StaticBox(panel, label="Layers")
        layer_box_sizer = wx.StaticBoxSizer(layer_box, wx.VERTICAL)
        layer_scroll = wx.ScrolledWindow(panel, style=wx.VSCROLL)
        layer_scroll.SetScrollRate(0, 10)
        layer_inner = wx.WrapSizer(wx.HORIZONTAL)

        self.layer_checks = {}
        for layer in self.pcb_data.board_info.copper_layers:
            cb = wx.CheckBox(layer_scroll, label=layer)
            # Default to all copper layers defined in the PCB
            cb.SetValue(True)
            cb.SetToolTip(f"Include {layer} for routing")
            self.layer_checks[layer] = cb
            layer_inner.Add(cb, 0, wx.ALL, 3)

        layer_scroll.SetSizer(layer_inner)
        layer_box_sizer.Add(layer_scroll, 1, wx.EXPAND)

        self.check_stackup_btn = wx.Button(panel, label="Check Stackup (AI)")
        self.check_stackup_btn.SetToolTip(
            "Run the recommend-stackup skill: reviews the board's physical stackup, "
            "flags untouched KiCad defaults (which skew impedance calculations), and "
            "recommends a fab-realistic stackup. Analysis only - shows a report.")
        self.check_stackup_btn.Bind(wx.EVT_BUTTON, self._on_check_stackup)
        layer_box_sizer.Add(self.check_stackup_btn, 0, wx.ALL, 3)
        return layer_box_sizer

    def _on_check_stackup(self, event):
        """Run recommend-stackup headless and show the report (issue #40)."""
        from .ai_gui import run_skill_dialog, board_path_for_analysis
        from .ai_backend import ANALYSIS_CONSTRAINT

        board = board_path_for_analysis(self.board_filename)
        if board is None:
            return
        value = run_skill_dialog(
            self, "AI: check stackup",
            "recommend-stackup", os.path.abspath(board),
            ANALYSIS_CONSTRAINT + " After the report, end "
            "your reply with exactly one line of the form RESULT=<copper "
            "layer count you recommend> (a bare integer), e.g. RESULT=4",
            intro=f"Running recommend-stackup on {os.path.basename(board)} ...\n"
                  "(local analysis; typically a minute or two)",
            ai_params=self._ai_params())
        if value is not None:
            board_layers = len(self.pcb_data.board_info.copper_layers)
            note = ""
            try:
                if int(value) != board_layers:
                    note = (f" (board currently has {board_layers}; change it in "
                            "Board Setup before impedance-controlled routing)")
            except ValueError:
                pass
            self._append_log(f"AI recommends {value} copper layers{note}\n")

    def _on_browse_fab_overrides(self, event):
        """Browse for a fab-floor override file; remember it as a recent favourite."""
        cur = self.fab_overrides_path.GetValue().strip()
        ddir = os.path.dirname(cur) if cur else ""
        with wx.FileDialog(self, "Select fab-floor override file", defaultDir=ddir,
                           wildcard="Override files (*.txt;*.cfg)|*.txt;*.cfg|All files (*.*)|*.*",
                           style=wx.FD_OPEN | wx.FD_FILE_MUST_EXIST) as dlg:
            if dlg.ShowModal() == wx.ID_CANCEL:
                return
            self._add_recent_fab_override(dlg.GetPath())

    def _on_browse_net_clearances(self, event):
        """Browse for a per-net clearance JSON file (--net-clearances)."""
        cur = self.net_clearances_path.GetValue().strip()
        ddir = os.path.dirname(cur) if cur else ""
        with wx.FileDialog(self, "Select per-net clearance file", defaultDir=ddir,
                           wildcard="JSON files (*.json)|*.json|All files (*.*)|*.*",
                           style=wx.FD_OPEN | wx.FD_FILE_MUST_EXIST) as dlg:
            if dlg.ShowModal() == wx.ID_CANCEL:
                return
            self.net_clearances_path.SetValue(dlg.GetPath())

    def _add_recent_fab_override(self, path):
        """Put `path` at the top of the override-file dropdown (deduped, capped)."""
        if not path:
            return
        items = [path] + [s for s in self.fab_overrides_path.GetStrings() if s != path]
        del items[8:]
        self.fab_overrides_path.Set(items)
        self.fab_overrides_path.SetValue(path)
        self._revalidate_fab_floors()

    def _fab_floor_for_ctrl(self, ctrl_name, laser=None):
        """Physical fab floor (mm) for a Basic-tab spin control (fab_floor_for_param:
        the advanced rung, or the override file -- the selected tier does not move
        it), or None if the control has no fab floor / no board loaded.
        ``laser``: the via controls hold a laser-drilled micro via (#1842), which
        that floor does not bind -- None reads it off the route tab's Via Span,
        so the controls can hold the micro via route.py would take."""
        if ctrl_name in ('via_size', 'via_drill') and (
                self._via_span_laser() if laser is None else laser):
            return None
        try:
            from fab_tiers import fab_floor_for_param, parse_fab_overrides
            ncu = len(self.pcb_data.board_info.copper_layers) or 2
            tier = self.fab_tier.GetString(self.fab_tier.GetSelection())
            path = self.fab_overrides_path.GetValue().strip()
            ovr = parse_fab_overrides(path) if path and os.path.isfile(path) else {}
            return fab_floor_for_param(ctrl_name, ncu, tier, ovr,
                                       thickness=self._board_thickness())
        except Exception:
            return None

    def _revalidate_fab_floors(self, event=None):
        """Re-pin every fab-floored Basic-tab spin control after the fab tier or
        override file changes (an override can RAISE a floor above the current value)."""
        pinned = []
        for name in ('track_width', 'clearance', 'via_size', 'via_drill',
                     'hole_to_hole_clearance', 'board_edge_clearance'):
            ctrl = getattr(self, name, None)
            floor = self._fab_floor_for_ctrl(name)
            if ctrl is not None and floor is not None and ctrl.GetValue() < floor - 1e-9:
                self._drc_validating = True
                try:
                    ctrl.SetValue(floor)
                finally:
                    self._drc_validating = False
                pinned.append(f"{name.replace('_', ' ')} -> {floor:.4f} mm")
        if pinned and event is not None:
            wx.CallAfter(
                wx.MessageBox,
                "Pinned to the new fab floor:\n  " + "\n  ".join(pinned),
                "Fab Floor", wx.OK | wx.ICON_INFORMATION)
        if event is not None:
            event.Skip()

    def _create_basic_options_panel(self, panel):
        """Create the basic options panel for the Basic tab."""
        options_box = wx.StaticBox(panel, label="Options")
        options_box_sizer = wx.StaticBoxSizer(options_box, wx.VERTICAL)
        options_scroll = wx.ScrolledWindow(panel, style=wx.VSCROLL)
        options_scroll.SetScrollRate(0, 10)
        options_inner = wx.BoxSizer(wx.VERTICAL)

        # #581: via-in-pad policy, shared by EVERY step (route, diff, planes,
        # fanout). Checked (default) = via-in-pad allowed (pre-#581 behavior);
        # unchecked = the spin's clearance keeps ALL placed vias off same-net
        # SMD pads (escape vias, rescue vias, tap vias; fanout runs dog-bone).
        # Moved here from the Planes tab -- one policy for the whole session.
        self.via_in_pad_check = wx.CheckBox(options_scroll,
                                            label="Allow via-in-pad")
        self.via_in_pad_check.SetValue(True)
        self.via_in_pad_check.SetToolTip(
            "When checked (default), vias may be placed on same-net pads. "
            "Uncheck to keep EVERY placed via (escape, rescue, tap, stitch) "
            "at 'Same-net Pad Clearance' from same-net SMD pads; BGA/QFN "
            "fanout then runs dog-bone escapes (#581).")
        options_inner.Add(self.via_in_pad_check, 0, wx.ALL, 3)
        snpc_sizer = wx.BoxSizer(wx.HORIZONTAL)
        snpc_sizer.Add(wx.StaticText(options_scroll,
                                     label="Same-net Pad Clearance (mm):"),
                       0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        _snpc_r = defaults.PARAM_RANGES['same_net_pad_clearance']
        self.same_net_pad_clearance = wx.SpinCtrlDouble(
            options_scroll, min=_snpc_r['min'], max=_snpc_r['max'],
            initial=defaults.CLEARANCE, inc=_snpc_r['inc'])
        self.same_net_pad_clearance.SetDigits(_snpc_r['digits'])
        self.same_net_pad_clearance.SetToolTip(
            "Edge-to-edge clearance between placed vias and same-net SMD "
            "pads and the net's solder-paste openings (#962). Active only while 'Allow via-in-pad' is unchecked.")
        self.same_net_pad_clearance.Enable(False)  # sync with default-checked box
        self.via_in_pad_check.Bind(
            wx.EVT_CHECKBOX,
            lambda evt: self.same_net_pad_clearance.Enable(not evt.IsChecked()))
        snpc_sizer.Add(self.same_net_pad_clearance, 0)
        options_inner.Add(snpc_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Stub layer swaps
        self.enable_layer_switch = wx.CheckBox(options_scroll, label="Stub layer swaps")
        self.enable_layer_switch.SetValue(True)
        self.enable_layer_switch.SetToolTip("Enable stub layer switching optimization")
        options_inner.Add(self.enable_layer_switch, 0, wx.ALL, 3)

        # Move copper text
        self.move_text_check = wx.CheckBox(options_scroll, label="Move copper text to silkscreen")
        self.move_text_check.SetValue(True)
        self.move_text_check.SetToolTip("Move board text off copper layers (F.Cu/B.Cu to silkscreen, inner layers to Cmts.User) to prevent routing interference")
        options_inner.Add(self.move_text_check, 0, wx.ALL, 3)

        # Add teardrops
        self.add_teardrops_check = wx.CheckBox(options_scroll, label="Add teardrops")
        self.add_teardrops_check.SetValue(False)
        self.add_teardrops_check.SetToolTip("Add teardrop settings to every pad and via (this run's new vias included)")
        options_inner.Add(self.add_teardrops_check, 0, wx.ALL, 3)

        self.fix_drc_check = wx.CheckBox(options_scroll, label="Fix DRC settings after routing")
        self.fix_drc_check.SetValue(True)
        self.fix_drc_check.SetToolTip(
            "After routing, lower the live board's DRC Board Setup floors and the "
            "Default net class's CLEARANCE to the values just routed to (issue #160), "
            "so a manual DRC flags only genuine problems instead of stock-default "
            "noise. Never lowers net-class track/via draw sizes and never touches "
            "severities (#842/#856; see 'Relax DRC severities'). The board's next "
            "save persists it. Unticked, Escalation 'board' stops every descent "
            "at what KiCad grades the unchanged board at, since nothing will "
            "lower it: clearance at the Default class (#1262), every other size "
            "at its Board Setup minimum, or at the size asked for when that is "
            "already below it (#1287). "
            "Mirrors the CLI's auto-fix (route.py, off via --no-fix-drc-settings)")
        options_inner.Add(self.fix_drc_check, 0, wx.ALL, 3)

        # Guide corridor: follow a user-drawn polyline (issue #7)
        self.guide_corridor_check = wx.CheckBox(options_scroll, label="Follow User-layer guide path")
        self.guide_corridor_check.SetValue(defaults.GUIDE_CORRIDOR_ENABLED)
        self.guide_corridor_check.SetToolTip(
            "Route the selected nets so they follow a polyline you draw on a User layer "
            "(waypoints), avoiding obstacles. Multiple nets pack alongside without overlapping.")
        options_inner.Add(self.guide_corridor_check, 0, wx.ALL, 3)

        gc_sizer = wx.BoxSizer(wx.HORIZONTAL)
        gc_sizer.Add(wx.StaticText(options_scroll, label="Guide Layer:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.guide_corridor_layer_ctrl = wx.TextCtrl(options_scroll, value=defaults.GUIDE_CORRIDOR_LAYER, size=(70, -1))
        self.guide_corridor_layer_ctrl.SetToolTip("User layer the guide polyline is drawn on (e.g., User.1)")
        gc_sizer.Add(self.guide_corridor_layer_ctrl, 0, wx.RIGHT, 8)
        gc_sizer.Add(wx.StaticText(options_scroll, label="Spacing(mm):"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.guide_corridor_spacing_ctrl = wx.TextCtrl(options_scroll, value=str(defaults.GUIDE_CORRIDOR_SPACING), size=(45, -1))
        self.guide_corridor_spacing_ctrl.SetToolTip("Max mm between waypoints. 0 = only the drawn segment endpoints; "
                                                    ">0 subdivides long segments to follow curves more tightly.")
        gc_sizer.Add(self.guide_corridor_spacing_ctrl, 0)
        options_inner.Add(gc_sizer, 0, wx.EXPAND | wx.ALL, 3)

        self.clear_guide_layer_check = wx.CheckBox(options_scroll, label="Clear guide layer after routing")
        self.clear_guide_layer_check.SetValue(False)
        self.clear_guide_layer_check.SetToolTip(
            "After a successful route, delete the guide graphics from the guide layer so you "
            "can draw new ones. Only acts when 'Follow User-layer guide path' is enabled.")
        options_inner.Add(self.clear_guide_layer_check, 0, wx.ALL, 3)

        # Mask artwork keep-outs (route.py --mask-keepouts)
        self.mask_keepouts = wx.CheckBox(options_scroll, label="Keep out of mask artwork")
        self.mask_keepouts.SetValue(defaults.MASK_KEEPOUTS)
        self.mask_keepouts.SetToolTip(
            "Keep new copper out from under F.Mask/B.Mask graphics and footprint mask "
            "shapes on the same side (pad openings excepted), and out of the mask openings "
            "of other nets' pads where a net has another way. On by default; the artwork "
            "is read from the saved board file.")
        options_inner.Add(self.mask_keepouts, 0, wx.ALL, 3)

        # Keepout zone: keep tracks out of a user-drawn polygon (issue #27)
        self.keepout_check = wx.CheckBox(options_scroll, label="Keep out of User-layer polygon(s)")
        self.keepout_check.SetValue(defaults.KEEPOUT_ENABLED)
        self.keepout_check.SetToolTip(
            "Keep routed tracks out of any closed polygons you draw on a User layer. "
            "Applies to all nets being routed this run. Don't draw them over pads you need to route.")
        options_inner.Add(self.keepout_check, 0, wx.ALL, 3)

        ko_sizer = wx.BoxSizer(wx.HORIZONTAL)
        ko_sizer.Add(wx.StaticText(options_scroll, label="Keepout Layer:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.keepout_layer_ctrl = wx.TextCtrl(options_scroll, value=defaults.KEEPOUT_LAYER, size=(70, -1))
        self.keepout_layer_ctrl.SetToolTip("User layer the keepout polygons are drawn on (e.g., User.2)")
        ko_sizer.Add(self.keepout_layer_ctrl, 0)
        options_inner.Add(ko_sizer, 0, wx.EXPAND | wx.ALL, 3)

        self.clear_keepout_layer_check = wx.CheckBox(options_scroll, label="Clear keepout layer after routing")
        self.clear_keepout_layer_check.SetValue(False)
        self.clear_keepout_layer_check.SetToolTip(
            "After a successful route, delete the keepout polygons from the keepout layer so you "
            "can draw new ones. Only acts when 'Keep out of User-layer polygon(s)' is enabled.")
        options_inner.Add(self.clear_keepout_layer_check, 0, wx.ALL, 3)

        # Power nets
        power_sizer = wx.BoxSizer(wx.HORIZONTAL)
        power_sizer.Add(wx.StaticText(options_scroll, label="Power Nets:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.power_nets_ctrl = wx.TextCtrl(options_scroll)
        self.power_nets_ctrl.SetToolTip("Glob patterns for power nets (e.g., *GND* *VCC*)")
        power_sizer.Add(self.power_nets_ctrl, 1, wx.EXPAND | wx.RIGHT, 5)
        self.ask_ai_power_btn = wx.Button(options_scroll, label="Ask AI", style=wx.BU_EXACTFIT)
        self.ask_ai_power_btn.SetToolTip(
            "Run the analyze-power-nets skill: looks up component datasheets to "
            "identify power nets and recommend per-net track widths, then fills "
            "the Power Nets and Power Widths fields. Takes a few minutes (web lookups).")
        self.ask_ai_power_btn.Bind(wx.EVT_BUTTON, self._on_ask_ai_power_nets)
        power_sizer.Add(self.ask_ai_power_btn, 0)
        options_inner.Add(power_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Coplanar nets (#486): which nets the Coplanar Gap applies to.
        coplanar_sizer = wx.BoxSizer(wx.HORIZONTAL)
        coplanar_sizer.Add(wx.StaticText(options_scroll, label="Coplanar Nets:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.coplanar_nets_ctrl = wx.TextCtrl(options_scroll)
        self.coplanar_nets_ctrl.SetToolTip(
            "Glob patterns for nets that run through a same-layer ground pour "
            "(e.g., RF_* /USB/D*). Only meaningful with Coplanar Gap > 0 and "
            "Impedance enabled: matching nets get their width from the "
            "coplanar-waveguide-over-ground model, everyone else stays "
            "microstrip. EMPTY = every net in this run is treated as coplanar.")
        coplanar_sizer.Add(self.coplanar_nets_ctrl, 1, wx.EXPAND)
        options_inner.Add(coplanar_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Power net widths
        widths_sizer = wx.BoxSizer(wx.HORIZONTAL)
        widths_sizer.Add(wx.StaticText(options_scroll, label="Power Widths:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.power_widths_ctrl = wx.TextCtrl(options_scroll)
        self.power_widths_ctrl.SetToolTip("Track widths in mm for each power-net pattern (space-separated)")
        widths_sizer.Add(self.power_widths_ctrl, 1, wx.EXPAND)
        options_inner.Add(widths_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Power route neck-down (issue #72)
        self.power_tap_neckdown_check = wx.CheckBox(options_scroll, label="Power route neck-down")
        self.power_tap_neckdown_check.SetValue(True)
        self.power_tap_neckdown_check.SetToolTip("Retry failed wide power routes at the default track width, "
                                                 "narrow near the pads and wide where clearance allows")
        options_inner.Add(self.power_tap_neckdown_check, 0, wx.ALL, 3)

        # No BGA zones
        bga_sizer = wx.BoxSizer(wx.HORIZONTAL)
        bga_sizer.Add(wx.StaticText(options_scroll, label="No BGA Zones:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        # Default empty == CLI route.py's --no-bga-zones default (None): auto-detect
        # and ENABLE BGA exclusion zones. "ALL" here would disable them all, which
        # diverged from the CLI (GUI/CLI default parity).
        self.no_bga_zones_ctrl = wx.TextCtrl(options_scroll, value="")
        self.no_bga_zones_ctrl.SetToolTip("Disable BGA exclusion zones: component refs (e.g., U1 U3), ALL, or leave empty (default) to keep all BGA zones")
        bga_sizer.Add(self.no_bga_zones_ctrl, 1, wx.EXPAND)
        options_inner.Add(bga_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Via span (#1842): empty == CLI route.py's --via-span default (None:
        # through vias). Two layer names == the CLI's two values.
        span_sizer = wx.BoxSizer(wx.HORIZONTAL)
        span_sizer.Add(wx.StaticText(options_scroll, label="Via Span:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.via_span = wx.TextCtrl(options_scroll, value="")
        self.via_span.SetToolTip("Lay vias that join only this run of copper layers and route on those layers only: the top and bottom layer, e.g. 'F.Cu In1.Cu' (micro vias) or 'In1.Cu In6.Cu' (buried vias). Leave empty (default) for through vias.")
        span_sizer.Add(self.via_span, 1, wx.EXPAND)
        self.via_span_type = wx.Choice(options_scroll, choices=['auto', 'micro', 'blind', 'buried'])
        self.via_span_type.SetSelection(0)
        self.via_span_type.SetToolTip("The via type written for the span: auto reads it off the span (micro for two neighbouring layers one of which is an outer layer, blind for a longer span reaching one outer layer, buried otherwise).")
        span_sizer.Add(self.via_span_type, 0, wx.LEFT, 5)
        self.via_span_escape = wx.Choice(options_scroll, choices=['off', 'route', 'only'])
        self.via_span_escape.SetSelection(0)
        self.via_span_escape.SetToolTip("Escapes for a via span: 'route' first lays a via of the span and a short track at each surface pad of the selected nets, then routes; 'only' lays the escapes and routes nothing, leaving the nets for the next sub-stack's step. 'off' (default) lays none.")
        span_sizer.Add(self.via_span_escape, 0, wx.LEFT, 5)
        options_inner.Add(span_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Rip pre-existing nets (issue #103): make tracks committed by a
        # previous run eligible for rip-up during retry. Mirrors the CLI
        # --rip-existing-nets flag (fnmatch patterns; ALL = everything).
        rip_existing_sizer = wx.BoxSizer(wx.HORIZONTAL)
        rip_existing_sizer.Add(wx.StaticText(options_scroll, label="Rip Pre-Existing Nets:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.rip_existing_nets_ctrl = wx.TextCtrl(options_scroll, value="")
        self.rip_existing_nets_ctrl.SetToolTip("Let the router rip up tracks committed by a previous run when they block a retry: "
                                               "net-name patterns (e.g. /DDR* USB+), or ALL for every pre-existing net. "
                                               "Left empty, only small unprotected nets (<= 30 segments, <= 6 vias) may be "
                                               "ripped, each rerouted, restored or left its escape stub (#1156)")
        rip_existing_sizer.Add(self.rip_existing_nets_ctrl, 1, wx.EXPAND)
        options_inner.Add(rip_existing_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Force re-route (#515 / PR #533): rip and re-route from scratch every
        # net SELECTED for this run, even if already fully connected. Mirrors
        # the CLI --force-reroute flag; the protection rules live engine-side
        # (protected nets skipped unless named exactly, locked copper never
        # ripped, plane nets skipped, originals restored on a no-copper replan).
        self.force_reroute = wx.CheckBox(options_scroll, label="Force re-route selected nets")
        self.force_reroute.SetToolTip(
            "Rip and re-route from scratch every net selected for this run, even if "
            "already fully connected (replaces a connected-but-unwanted route). "
            "Protected nets (length-matched groups, routed diff pairs) are skipped "
            "unless selected by exact name; KiCad-locked copper is never ripped; "
            "plane nets are skipped (use the Planes tab). If the re-route fails "
            "outright, the original copper is restored. On the Differential "
            "Pairs tab the selected pairs are re-routed as coupled pairs.")
        options_inner.Add(self.force_reroute, 0, wx.ALL, 3)

        # Keep input copper (#84 / --keep-input-copper): the flip side of rip --
        # rip-existing gates whether the ROUTER may tear up pre-existing tracks
        # that block a retry; this gates whether the post-route CLEANUP passes
        # may sweep/rewrite the input's own copper. Placed next to rip so both
        # "leave my existing copper alone" controls sit together on the Basic tab.
        self.keep_input_copper = wx.CheckBox(options_scroll, label="Keep all input copper")
        self.keep_input_copper.SetToolTip(
            "Treat the board's pre-existing copper as read-only: the post-route cleanup "
            "passes never remove or rewrite it (fanout escape stubs, hand-routed nets), "
            "only this run's new copper is cleaned")
        options_inner.Add(self.keep_input_copper, 0, wx.ALL, 3)

        # --defer-audits (deferred_audits.py): named after the engine param,
        # so a plan step sets it by name. Not saved with the dialog's
        # settings: it belongs to one step of a chain, and a reopened dialog
        # that still deferred would leave the audits owed.
        self.defer_audits = wx.CheckBox(options_scroll, label="Defer audits to a later route step")
        self.defer_audits.SetToolTip(
            "For a route step that is NOT the last one: skip the end-of-run passes "
            "that only report (the final re-grade, the pour-cut, pad-contact and "
            "keep-out audits, the tap-via census). The next route run with this "
            "box clear runs them once, over the whole board. Copper-changing "
            "passes and the improvement gate still run. Leave it clear for the "
            "last route step")
        options_inner.Add(self.defer_audits, 0, wx.ALL, 3)

        # route.py --rails-only: the finishing step, named after the engine
        # param, so a plan's last step sets it by name. Not saved with the
        # dialog's settings: a reopened dialog that still had it would route
        # nothing.
        self.rails_only = wx.CheckBox(options_scroll, label="Only widen the power tracks (last step)")
        self.rails_only.SetToolTip(
            "The finishing step, once nothing is left to route: route no net, and "
            "draw the power nets' tracks as wide as they fit where they lie, up to "
            "the width asked for (Power Widths, else the widths the routing steps "
            "were given). No track moves. Every net is looked at, whatever is "
            "selected. A later routing step would find less room, so run it last")
        options_inner.Add(self.rails_only, 0, wx.ALL, 3)

        # --class-track-widths: named after the engine param, so a plan step
        # sets it by name.
        self.class_track_widths = wx.CheckBox(
            options_scroll, label="Net-class widths with a set track width")
        self.class_track_widths.SetToolTip(
            "With the Track Width override checked: every net of a non-Default "
            "net class still routes at its OWN class width (the override then "
            "sizes the Default class only), as when the override is unchecked; "
            "a power net with a class width of its own routes at the wider of "
            "it and its power width. Kept through rip-up and reroute. "
            "(--class-track-widths)")
        options_inner.Add(self.class_track_widths, 0, wx.ALL, 3)

        # #536 octolinear smoothing, ON by default (the brief OFF default was
        # refuted by a 147-board A/B: ON 129 incomplete nets vs OFF 149). Named
        # `smoothing` to match the engine param, so the plan executor sets it by name.
        self.smoothing = wx.CheckBox(options_scroll, label="Smooth routes")
        self.smoothing.SetValue(True)
        self.smoothing.SetToolTip(
            "Collapse staircase micro-jogs into octolinear shortcuts (#536). ON by "
            "default: a 147-board corpus A/B measured smoothing ON at 129 incomplete "
            "nets and OFF at 149, so disabling it costs ~20 nets. Uncheck only to A/B.")
        options_inner.Add(self.smoothing, 0, wx.ALL, 3)

        # Layer costs
        layer_sizer = wx.BoxSizer(wx.HORIZONTAL)
        layer_sizer.Add(wx.StaticText(options_scroll, label="Layer Costs:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.layer_costs_ctrl = wx.TextCtrl(options_scroll)
        self.layer_costs_ctrl.SetToolTip("Per-layer cost multipliers 1.0-1000, or any negative value "
                                         "(e.g. -1) = forbidden (obstacle/via-span only, no routed copper). "
                                         "Empty: 1.0 everywhere on 4 and more layers but on an inner layer that is a "
                                         "plane (a ground's 3.0, supplies' alone 2.5); below, 1.0 on F.Cu and 3.0 on the others. "
                                         "Order: " + " ".join(self.pcb_data.board_info.copper_layers))
        layer_sizer.Add(self.layer_costs_ctrl, 1, wx.EXPAND)
        options_inner.Add(layer_sizer, 0, wx.EXPAND | wx.ALL, 3)

        options_scroll.SetSizer(options_inner)
        options_box_sizer.Add(options_scroll, 1, wx.EXPAND)
        return options_box_sizer

    def _on_ask_ai_power_nets(self, event):
        """Run analyze-power-nets headless and fill the Power Nets and
        Power Widths fields from its recommendation (issue #34)."""
        from .ai_gui import run_skill_dialog, board_path_for_analysis
        from .ai_backend import ANALYSIS_CONSTRAINT

        board = board_path_for_analysis(self.board_filename)
        if board is None:
            return
        value = run_skill_dialog(
            self, "AI: analyze power nets",
            "analyze-power-nets", os.path.abspath(board),
            ANALYSIS_CONSTRAINT + " After the report, end "
            "your reply with exactly one line of the form "
            "RESULT=--power-nets <space-separated glob patterns> "
            "--power-nets-widths <space-separated widths in mm>, "
            'e.g. RESULT=--power-nets "*GND*" "*VCC*" --power-nets-widths 0.5 0.4',
            intro=f"Running analyze-power-nets on {os.path.basename(board)} ...\n"
                  "(datasheet lookups; typically a few minutes)",
            ai_params=self._ai_params())
        if value is not None:
            self._apply_power_nets_recommendation(value)

    def _apply_power_nets_recommendation(self, value):
        """Validate the AI's RESULT value and fill the power-net fields."""
        parsed = self._parse_power_nets_result(value)
        if parsed is None:
            self._append_log(f"AI: unusable power-nets recommendation {value!r}\n")
            return
        patterns, widths = parsed
        self.power_nets_ctrl.SetValue(" ".join(patterns))
        self.power_widths_ctrl.SetValue(" ".join(f"{w:g}" for w in widths))
        self._append_log(
            "AI recommended power nets: "
            + ", ".join(f"{p} -> {w:g}mm" for p, w in zip(patterns, widths)) + "\n")

    @staticmethod
    def _parse_power_nets_result(value):
        """Parse '--power-nets <patterns> --power-nets-widths <widths>'.

        Returns (patterns, widths) or None. Widths must be positive floats,
        one per pattern (first matching pattern wins, same as the CLI).
        """
        import shlex
        try:
            tokens = shlex.split(value)
        except ValueError:
            return None
        patterns, widths = [], []
        bucket = None
        for token in tokens:
            if token == "--power-nets":
                bucket = patterns
            elif token == "--power-nets-widths":
                bucket = widths
            elif token.startswith("--") or bucket is None:
                bucket = None  # unknown flag: ignore its values
            else:
                bucket.append(token)
        if not patterns or len(patterns) != len(widths):
            return None
        try:
            float_widths = [float(w) for w in widths]
        except ValueError:
            return None
        if any(w <= 0 for w in float_widths):
            return None
        return patterns, float_widths

    def _create_options_panel(self, panel):
        """Create the advanced options panel (MPS, crossing, length matching, debug)."""
        options_box = wx.StaticBox(panel, label="Options")
        options_box_sizer = wx.StaticBoxSizer(options_box, wx.VERTICAL)
        options_scroll = wx.ScrolledWindow(panel, style=wx.VSCROLL)
        options_scroll.SetScrollRate(0, 10)
        options_inner = wx.BoxSizer(wx.VERTICAL)

        # DRC settings fix (sub-options of the Basic tab's "Fix DRC settings
        # after routing" toggle) -- kept at the top of the Options box.
        drc_label = wx.StaticText(options_scroll, label="DRC Settings Fix:")
        drc_label.SetFont(drc_label.GetFont().Bold())
        options_inner.Add(drc_label, 0, wx.LEFT | wx.TOP, 3)

        self.relax_drc_severities_check = wx.CheckBox(
            options_scroll, label="Relax non-routing DRC severities in the project")
        self.relax_drc_severities_check.SetValue(False)
        self.relax_drc_severities_check.SetToolTip(
            "When 'Fix DRC settings after routing' runs (Route tab), ALSO lower the "
            "project's DRC severities for categories routing cannot fix: courtyard "
            "shapes, solder-mask bridges and footprint/library issues (incl. "
            "annular_width) -> ignore; starved_thermal and courtyards_overlap -> "
            "warning. OFF by default (#856): a routing step never changes what the "
            "project counts as a violation unless asked. Matches the CLI's "
            "--relax-drc-severities; the previous values are kept in the project.")
        options_inner.Add(self.relax_drc_severities_check, 0, wx.ALL, 3)

        options_inner.AddSpacer(10)

        # MPS options
        mps_label = wx.StaticText(options_scroll, label="MPS Options:")
        mps_label.SetFont(mps_label.GetFont().Bold())
        options_inner.Add(mps_label, 0, wx.LEFT | wx.TOP, 3)

        self.mps_reverse_rounds = wx.CheckBox(options_scroll, label="Reverse MPS rounds")
        self.mps_reverse_rounds.SetToolTip("Route most-conflicting groups first instead of least-conflicting")
        options_inner.Add(self.mps_reverse_rounds, 0, wx.ALL, 3)

        self.mps_layer_swap = wx.CheckBox(options_scroll, label="MPS layer swap")
        self.mps_layer_swap.SetToolTip("Enable MPS-aware layer swaps to reduce crossing conflicts")
        options_inner.Add(self.mps_layer_swap, 0, wx.ALL, 3)

        self.mps_segment_intersection = wx.CheckBox(options_scroll, label="MPS segment intersection")
        self.mps_segment_intersection.SetToolTip("Force MPS to use segment intersection for crossing detection")
        options_inner.Add(self.mps_segment_intersection, 0, wx.ALL, 3)

        options_inner.AddSpacer(10)

        # Crossing/swap options
        self.no_crossing_layer_check = wx.CheckBox(options_scroll, label="Ignore crossing layers")
        self.no_crossing_layer_check.SetToolTip("Count crossings regardless of layer overlap")
        options_inner.Add(self.no_crossing_layer_check, 0, wx.ALL, 3)

        self.can_swap_to_top = wx.CheckBox(options_scroll, label="Allow swap to top layer")
        self.can_swap_to_top.SetToolTip("Allow swapping stubs to F.Cu (top layer)")
        options_inner.Add(self.can_swap_to_top, 0, wx.ALL, 3)

        # Crossing penalty
        crossing_sizer = wx.BoxSizer(wx.HORIZONTAL)
        crossing_sizer.Add(wx.StaticText(options_scroll, label="Crossing Penalty:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        r = defaults.PARAM_RANGES['crossing_penalty']
        self.crossing_penalty = wx.SpinCtrlDouble(options_scroll, min=r['min'], max=r['max'],
                                                   initial=defaults.CROSSING_PENALTY, inc=r['inc'])
        self.crossing_penalty.SetDigits(r['digits'])
        self.crossing_penalty.SetToolTip("Penalty for crossing assignments in target swap optimization")
        crossing_sizer.Add(self.crossing_penalty, 1, wx.EXPAND)
        options_inner.Add(crossing_sizer, 0, wx.EXPAND | wx.ALL, 3)

        options_inner.AddSpacer(10)

        # Length matching
        length_label = wx.StaticText(options_scroll, label="Length Matching:")
        length_label.SetFont(length_label.GetFont().Bold())
        options_inner.Add(length_label, 0, wx.LEFT | wx.TOP, 3)

        group_sizer = wx.BoxSizer(wx.HORIZONTAL)
        group_sizer.Add(wx.StaticText(options_scroll, label="Groups:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.length_match_groups_ctrl = wx.TextCtrl(options_scroll)
        self.length_match_groups_ctrl.SetToolTip("Net patterns to length-match (comma-separated groups, e.g., 'DATA*,ADDR*')")
        group_sizer.Add(self.length_match_groups_ctrl, 1, wx.EXPAND)
        options_inner.Add(group_sizer, 0, wx.EXPAND | wx.ALL, 3)

        length_params_sizer = wx.BoxSizer(wx.HORIZONTAL)
        length_params_sizer.Add(wx.StaticText(options_scroll, label="Tolerance:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        r = defaults.PARAM_RANGES['length_match_tolerance']
        self.length_match_tolerance = wx.SpinCtrlDouble(options_scroll, min=r['min'], max=r['max'],
                                                        initial=defaults.LENGTH_MATCH_TOLERANCE, inc=r['inc'])
        self.length_match_tolerance.SetDigits(r['digits'])
        self.length_match_tolerance.SetToolTip("Acceptable length difference in mm for matched nets")
        length_params_sizer.Add(self.length_match_tolerance, 0, wx.RIGHT, 5)
        # #1503: a diff pair a .kicad_dru P/N skew rule binds is matched to the
        # rule's max unless this is ticked (the CLI's explicit
        # --length-match-tolerance); ticked, every matched pair takes the value
        self.length_match_tolerance_check = wx.CheckBox(options_scroll, label="over .kicad_dru")
        self.length_match_tolerance_check.SetValue(False)
        self.length_match_tolerance_check.SetToolTip(
            "Diff pairs: match every pair's P/N skew to this tolerance, over a "
            ".kicad_dru skew rule (within_diff_pairs). Unticked, a pair such a rule "
            "binds is matched to the rule's max.")
        length_params_sizer.Add(self.length_match_tolerance_check, 0,
                                wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 10)
        length_params_sizer.Add(wx.StaticText(options_scroll, label="Amplitude:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        r = defaults.PARAM_RANGES['meander_amplitude']
        self.meander_amplitude = wx.SpinCtrlDouble(options_scroll, min=r['min'], max=r['max'],
                                                   initial=defaults.MEANDER_AMPLITUDE, inc=r['inc'])
        self.meander_amplitude.SetDigits(r['digits'])
        self.meander_amplitude.SetToolTip("Height of meander waves for length matching")
        length_params_sizer.Add(self.meander_amplitude, 0)
        options_inner.Add(length_params_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Own row: a third spin control overflows the Tolerance/Amplitude row
        spacing_sizer = wx.BoxSizer(wx.HORIZONTAL)
        spacing_sizer.Add(wx.StaticText(options_scroll, label="Arm spacing (x width):"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        r = defaults.PARAM_RANGES['meander_spacing']
        self.meander_spacing = wx.SpinCtrlDouble(options_scroll, min=r['min'], max=r['max'],
                                                 initial=defaults.MEANDER_SPACING, inc=r['inc'])
        self.meander_spacing.SetDigits(r['digits'])
        self.meander_spacing.SetToolTip("Centre-to-centre spacing of adjacent meander arms, in multiples of the track width (2 = 2W)")
        spacing_sizer.Add(self.meander_spacing, 0)
        options_inner.Add(spacing_sizer, 0, wx.EXPAND | wx.ALL, 3)

        # Time matching option
        time_match_sizer = wx.BoxSizer(wx.HORIZONTAL)
        self.time_matching_check = wx.CheckBox(options_scroll, label="Time matching")
        self.time_matching_check.SetValue(False)
        self.time_matching_check.SetToolTip("Match propagation time instead of length (accounts for layer dielectric)")
        time_match_sizer.Add(self.time_matching_check, 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 10)
        time_match_sizer.Add(wx.StaticText(options_scroll, label="Time tol (ps):"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        r = defaults.PARAM_RANGES['time_match_tolerance']
        self.time_match_tolerance = wx.SpinCtrlDouble(options_scroll, min=r['min'], max=r['max'],
                                                      initial=defaults.TIME_MATCH_TOLERANCE, inc=r['inc'])
        self.time_match_tolerance.SetDigits(r['digits'])
        self.time_match_tolerance.SetToolTip("Acceptable time variance in picoseconds")
        time_match_sizer.Add(self.time_match_tolerance, 0)
        options_inner.Add(time_match_sizer, 0, wx.EXPAND | wx.ALL, 3)

        options_inner.AddSpacer(10)

        # Debug options
        debug_label = wx.StaticText(options_scroll, label="Debug:")
        debug_label.SetFont(debug_label.GetFont().Bold())
        options_inner.Add(debug_label, 0, wx.LEFT | wx.TOP, 3)

        self.debug_lines_check = wx.CheckBox(options_scroll, label="Add debug visualization lines")
        self.debug_lines_check.SetValue(False)
        self.debug_lines_check.SetToolTip("Add routing paths to User layers for debugging")
        options_inner.Add(self.debug_lines_check, 0, wx.ALL, 3)

        self.verbose_check = wx.CheckBox(options_scroll, label="Verbose output")
        self.verbose_check.SetToolTip("Print detailed diagnostic output")
        options_inner.Add(self.verbose_check, 0, wx.ALL, 3)

        self.skip_routing_check = wx.CheckBox(options_scroll, label="Skip routing (swaps only)")
        self.skip_routing_check.SetToolTip("Skip actual routing, only do swaps and write debug info")
        options_inner.Add(self.skip_routing_check, 0, wx.ALL, 3)

        self.debug_memory_check = wx.CheckBox(options_scroll, label="Debug memory")
        self.debug_memory_check.SetToolTip("Print memory usage statistics at key points")
        options_inner.Add(self.debug_memory_check, 0, wx.ALL, 3)

        self.stats_check = wx.CheckBox(options_scroll, label="Show A* statistics")
        self.stats_check.SetToolTip("Show A* search statistics (iterations, expansions, etc.)")
        options_inner.Add(self.stats_check, 0, wx.ALL, 3)

        options_scroll.SetSizer(options_inner)
        options_box_sizer.Add(options_scroll, 1, wx.EXPAND)
        return options_box_sizer

    def _create_progress_panel(self, panel):
        """Create the progress panel."""
        progress_box = wx.StaticBox(panel, label="Progress")
        progress_sizer = wx.StaticBoxSizer(progress_box, wx.VERTICAL)

        self.progress_bar = wx.Gauge(panel, range=100)
        progress_sizer.Add(self.progress_bar, 0, wx.EXPAND | wx.ALL, 5)

        self.status_text = wx.StaticText(panel, label="Ready")
        progress_sizer.Add(self.status_text, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        return progress_sizer

    def _create_buttons_panel(self, panel):
        """Create the buttons panel."""
        button_sizer = wx.BoxSizer(wx.HORIZONTAL)

        self.route_btn = wx.Button(panel, label="Route")
        self.route_btn.SetToolTip("Start routing selected nets")
        self.route_btn.Bind(wx.EVT_BUTTON, self._on_route)
        button_sizer.Add(self.route_btn, 1, wx.RIGHT, 5)

        self.cancel_btn = wx.Button(panel, label="Close")
        self.cancel_btn.SetToolTip("Close dialog (or cancel routing if in progress)")
        self.cancel_btn.Bind(wx.EVT_BUTTON, self._on_cancel_or_close)
        button_sizer.Add(self.cancel_btn, 1)

        return button_sizer

    def _on_cancel_or_close(self, event):
        """Handle cancel/close button - cancel if routing, otherwise close dialog."""
        if self._routing_thread and self._routing_thread.is_alive():
            # Routing is running - cancel it
            self._cancel_requested = True
            self.status_text.SetLabel(CANCELLING)
        elif self.route_btn.IsEnabled():
            # Not routing - close the modal dialog
            self.EndModal(wx.ID_CANCEL)

    def _create_log_tab(self):
        """Create the Log tab."""
        log_panel = wx.Panel(self.notebook)
        log_sizer = wx.BoxSizer(wx.VERTICAL)

        # Log output text control
        self.log_text = wx.TextCtrl(
            log_panel,
            style=wx.TE_MULTILINE | wx.TE_READONLY | wx.TE_RICH2 | wx.HSCROLL | wx.VSCROLL | wx.ALWAYS_SHOW_SB
        )
        font = wx.Font(10, wx.FONTFAMILY_TELETYPE, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_NORMAL)
        self.log_text.SetFont(font)
        log_sizer.Add(self.log_text, 1, wx.EXPAND | wx.ALL, 5)

        # Clear log button
        clear_log_btn = wx.Button(log_panel, label="Clear Log")
        clear_log_btn.SetToolTip("Clear all log output")
        clear_log_btn.Bind(wx.EVT_BUTTON, self._on_clear_log)
        log_sizer.Add(clear_log_btn, 0, wx.ALIGN_RIGHT | wx.RIGHT | wx.BOTTOM, 5)

        log_panel.SetSizer(log_sizer)
        return log_panel

    def _create_fanout_tab(self):
        """Create the Fanout tab for BGA/QFN fanout operations."""
        from .fanout_gui import FanoutTab

        def get_shared_params():
            # Per-layer cost multipliers from the shared Basic-tab control, so
            # the BGA fanout honors them like route/diff do (issue #288):
            # negative = no escape copper on that layer (soon-to-be-plane),
            # weights fill cheaper layers first. Empty/invalid -> [].
            layer_costs = self._selected_layer_costs()
            return {
                # #2104: the one "Move copper text to silkscreen" box decides
                # for the fanout apply too (the fanout writers always move it).
                'move_copper_text': self.move_text_check.GetValue(),
                'track_width': self._effective_track_width(),
                # #861: where that width came from, so the fanout log can say
                # "0.2 mm from the board's Default net class" instead of
                # leaving the user to guess why a typed 3 mil was not used.
                'track_width_from_class': not self.track_width_check.GetValue(),
                'clearance': self._effective_clearance(),
                'via_size': self._effective_via_size(),
                'via_from_class': not (self.via_size_check.GetValue()
                                        or self.via_drill_check.GetValue()),
                'via_drill': self._effective_via_drill(),
                'layers': self._get_selected_layers(),
                'layer_costs': layer_costs,
                # Use the diff tab's EFFECTIVE gap (net-class default or override,
                # fab-floored) -- the same value the diff router / CLI use -- so BGA
                # fanout escapes P/N at the gap the pairs are then routed at (#439:
                # was reading the raw control, which diverged when the gap override
                # was unchecked).
                'diff_pair_gap': self.differential_tab._effective_diff_pair_gap(),
                # Escape stub ends are snapped to this grid so the router gets
                # on-grid terminals (issue #149); use the Basic tab's grid step.
                'grid_step': self.grid_step.GetValue(),
                'fab_tier': self.fab_tier.GetString(self.fab_tier.GetSelection()),
                'fab_overrides_path': self.fab_overrides_path.GetValue().strip(),
                'escalation': self._escalation_policy(),
                'board_floors': self._board_floor_dict(),
                'board_thickness': self._board_thickness(),  # #502
                # #1914: derived from the board (no control): the
                # copper-to-hole clearance the descent ladder prefers a
                # via's ring to hold (fab_tiers.set_via_hole_clearance).
                'hole_clearance': self._board_hole_clearance(),
                # #1262: what KiCad grades a Default net at when the DRC
                # settings writeback is off (fix_drc_settings False).
                'default_class_clearance': self._default_class_clearance(),
                # #2106: the drill hole-to-hole floor of every via the
                # escape places, resolved exactly as the Route tab's
                # (bga_fanout.py / qfn_fanout.py --hole-to-hole-clearance);
                # the floor used is written back when the step places a via.
                'hole_to_hole_clearance': self._effective_hole_to_hole_clearance(),
                # Edge.Cuts keep-out for QFN escape stubs/vias (issue #288);
                # 0 = fall back to the copper clearance inside generate_qfn_fanout.
                'board_edge_clearance': self._effective_board_edge_clearance(),
                # #733 follow-up: the cap repair's edge margin is NOT read from
                # this dialog's shared "Min Edge Clearance" control. It is a
                # placement margin, the signal keep-out above is a routing one,
                # and they only share a CLI flag SPELLING across two independent
                # tools. It lives on the BGA panel's Cap Placement box
                # (fanout_tab.bga_options.cap_board_edge_clearance) and reaches
                # the engine through the cap_* config spread. Absent here means
                # the engine resolves it, exactly as an omitted CLI flag does.
                # #489 section 9: the ONE shared "Add teardrops" checkbox now
                # reaches fanout too -- it is the step where a track-to-via
                # teardrop matters most.
                'add_teardrops': self.add_teardrops_check.GetValue(),
                # #1318: the route tab's power nets/widths, as the planes tab
                # takes them -- qfn_fanout lays a power net's stub at its
                # width where it fits (qfn_fanout.py --power-nets). None when
                # the fields are empty or the counts disagree.
                **self._fanout_power_nets(),
                # #693: the fanout tab's shared params were the ONE set that
                # did not carry this, so its live-floor writeback had nothing
                # to gate on. Unchecked must mean "change no DRC setting" on
                # every tab, not just the ones that happened to pass it.
                'fix_drc_settings': self.fix_drc_check.GetValue(),
                # #768: and the same tab was the ONE that never carried the
                # Min-Clearance override either. That control is the GUI's
                # counterpart of "--clearance was GIVEN" -- ai_plan.py
                # :1279-1282 spells the equivalence where it clamps ("only when
                # this plan routed with a --clearance ceiling (the Min-Clearance
                # override the executor checks when a step sets clearance)")
                # -- and the cap pass needs it for exactly that:
                # unchecked means the board's own classes stand, so they are
                # what the pass must price at.
                'clamp_netclasses': self._ceiling_on(),
                # #768: the CEILING itself, and it must be the override
                # rather than `_effective_clearance()`. That helper already
                # returns min(Default class, override), which is correct for the
                # BASE and wrong for the ceiling: a class sitting BETWEEN the
                # two would be capped to the Default class instead of to the
                # number the operator typed. None when the box is unchecked,
                # which gives this the same one-value contract `--clearance`
                # has -- the presence of a value IS the switch.
                'clearance_ceiling': self._class_ceiling(),
                # The PLACEMENT ceiling (#768): place_fanout_clearance.py's
                # own --clearance is still a ceiling by contract, so the
                # fanout tab's cap pass follows the Min Clearance override
                # alone, without the routing tabs' class-ceiling box.
                'placement_clearance_ceiling': (self._pinned_override()
                                                if self.clearance_check.GetValue()
                                                else None),
                'placement_clamp_netclasses': self.clearance_check.GetValue(),
                # #581: one via-in-pad policy for every step (Basic tab).
                # > 0 -> BGA under-pad escapes run dog-bone, QFN via-in-pad off.
                'same_net_pad_clearance': self._same_net_pad_clearance_value(),
                # #1842: the route tab's Via Span, as bga_fanout.py /
                # qfn_fanout.py --via-span
                'via_span': (self.via_span.GetValue().replace(',', ' ').split() or None),
                'via_span_type': (self.via_span_type.GetStringSelection()
                                  if self.via_span_type.GetStringSelection()
                                  in ('micro', 'blind', 'buried') else None),
            }

        return FanoutTab(
            self.notebook,
            self.pcb_data,
            self.board_filename,
            get_shared_params=get_shared_params,
            on_fanout_complete=self._on_tab_operation_complete,
            get_connectivity_check=self._get_connectivity_check_fn,
            sync_pcb_data_callback=self._sync_pcb_data_from_board,
            append_log=self._append_log,
            get_lattice_sizes=self._lattice_sizes,
            # The QFN lattice (an awx tool, like the bus step) runs under the
            # Bus tab's Python when it is set, else KiCad's own.
            get_awx_python=self._bus_python,
        )

    def _bus_python(self):
        """The Bus tab's Python field, '' when it is empty."""
        tab = getattr(self, 'bus_tab', None)
        return tab.options.bus_python.GetValue() if tab is not None else ''

    def _lattice_sizes(self):
        """The QFN lattice option's sizes (awx/qfn_lattice.py's flags), from
        the shared panel's override boxes as the Bus tab takes its own: each
        ticked one, the rest omitted -- the CLI then reads the board's Default
        net class. The lattice takes one clearance, the Default class's: Min
        Clearance is --clearance, capped at the board's Default class when
        the Clearance ceiling box is ticked, as that box caps the class."""
        sizes = {}
        if self.clearance_check.GetValue():
            v = self.clearance.GetValue()
            sizes['clearance'] = min(v, self._board_clearance()) if self._ceiling_on() else v
        for name in ('track_width', 'via_size', 'via_drill'):
            if getattr(self, name + '_check').GetValue():
                sizes[name] = getattr(self, name).GetValue()
        return sizes

    def _bus_sizes(self):
        """The bus step's sizes, as route_bus.py's flags: each one the shared
        panel's override box gives (ticked), the rest omitted -- the step then
        resolves them as route.py does, the board's Default class (the CLI's
        omitted flag). Min Clearance is `--clearance-ceiling` with the
        Clearance ceiling box ticked, else `--clearance` (#530), as a plan's
        clearance_ceiling / clearance params set them."""
        sizes = {}
        if self.clearance_check.GetValue():
            sizes['clearance_ceiling' if self._ceiling_on() else 'clearance'] = \
                self.clearance.GetValue()
        for name in ('track_width', 'via_size', 'via_drill', 'hole_to_hole_clearance'):
            if getattr(self, name + '_check').GetValue():
                sizes[name] = getattr(self, name).GetValue()
        if self.edge_clearance_check.GetValue():
            sizes['board_edge_clearance'] = self.board_edge_clearance.GetValue()
        return sizes

    def _create_bus_tab(self):
        """Create the Bus tab: the bus step, awx/route_bus.py, as a child
        process on a snapshot of the board (bus_gui)."""
        from .bus_gui import BusTab
        return BusTab(
            self.notebook,
            self.pcb_data,
            self.board_filename,
            get_sizes=self._bus_sizes,
            on_complete=self._on_tab_operation_complete,
            append_log=self._append_log,
            sync_pcb_data_callback=self._sync_pcb_data_from_board,
            get_fix_drc=lambda: self.fix_drc_check.GetValue(),
            get_escalation=lambda: self.escalation.GetStringSelection(),
        )

    def _create_planes_tab(self):
        """Create the Planes tab for copper plane creation and repair."""
        from .planes_gui import PlanesTab

        def get_shared_params():
            # Plane zones use the PLANE edge inset (board rule else PLANE_EDGE_CLEARANCE
            # 0.5, fab-floored) -- like the CLI plane scripts -- NOT the signal edge,
            # which would collapse a no-edge-rule board to the 0.2 fab floor.
            edge_clearance = self._effective_plane_edge_clearance()
            # Power nets/widths from the route tab, so plane rip-up re-routes a
            # ripped wide power net at its proper width, not the signal default
            # (matches the CLI passing --power-nets to repair_planes).
            power_nets = _split_net_list(self.power_nets_ctrl.GetValue()) or None
            try:
                power_widths = [float(w) for w in self.power_widths_ctrl.GetValue().split()] or None
            except ValueError:
                power_widths = None
            return {
                'track_width': self._effective_track_width(),
                'clearance': self._effective_clearance(),
                'via_size': self._effective_via_size(),
                'via_from_class': not (self.via_size_check.GetValue()
                                        or self.via_drill_check.GetValue()),
                'via_drill': self._effective_via_drill(),
                'grid_step': self.grid_step.GetValue(),
                'hole_to_hole_clearance': self._effective_hole_to_hole_clearance(),
                'max_iterations': int(self.max_iterations.GetValue()),
                'max_ripup': int(self.max_ripup.GetValue()),
                'board_edge_clearance': edge_clearance,
                # #381 D6: per-layer cost multipliers from the shared Basic-tab
                # control, so the Planes tab honors --layer-costs like the CLI
                # (route_planes.py) does; empty/invalid -> [] -> engine uses 1.0
                # (or its F.Cu/inner default). Previously dropped entirely.
                # The values AS TYPED plus the layers they may be written for:
                # the tab places them by name on ITS routing layers (F.Cu +
                # pour layers + B.Cu), which are not the selected layers
                # (gui_utils.layer_costs_for_layers).
                'layer_costs_typed': self._typed_layer_costs(),
                'layer_costs_selected_layers': self._get_selected_layers(),
                # Share the route tab's No-BGA-Zones intent so plane rip-up
                # reroutes match signal routing on BGA boards (issue #88).
                'no_bga_zones_text': self.no_bga_zones_ctrl.GetValue().strip(),
                'power_nets': power_nets,
                'power_nets_widths': power_widths,
                # Shared across all tabs: the single "Fix DRC settings after
                # routing" toggle lives on the Basic tab (issue #160).
                'fix_drc_settings': self.fix_drc_check.GetValue(),
                # #581: one via-in-pad policy for every step (Basic tab).
                'same_net_pad_clearance': self._same_net_pad_clearance_value(),
                'relax_drc_severities': self.relax_drc_severities_check.GetValue(),
                'clamp_netclasses': self._ceiling_on(),
                # #1492: the ceiling for the writeback's class clamp
                'clearance_ceiling': self._class_ceiling(),
                'fab_tier': self.fab_tier.GetString(self.fab_tier.GetSelection()),
                'fab_overrides_path': self.fab_overrides_path.GetValue().strip(),
                # route_planes.py --net-clearances: the Advanced tab's Net
                # Clearances File reaches the plane taps and GND vias too.
                'net_clearances_path': self.net_clearances_path.GetValue().strip(),
                'escalation': self._escalation_policy(),
                'board_floors': self._board_floor_dict(),
                'board_thickness': self._board_thickness(),  # #502
                # #1914: derived from the board (no control): the
                # copper-to-hole clearance the descent ladder prefers a
                # via's ring to hold (fab_tiers.set_via_hole_clearance).
                'hole_clearance': self._board_hole_clearance(),
                # #1262: what KiCad grades a Default net at when the DRC
                # settings writeback is off (fix_drc_settings False).
                'default_class_clearance': self._default_class_clearance(),
                # #489 section 9: planes_gui already READ config['add_teardrops']
                # for the create path, but nothing ever supplied it, so the
                # checkbox was dead here. Both plane modes get it now.
                'add_teardrops': self.add_teardrops_check.GetValue(),
                # #2104: the one "Move copper text to silkscreen" box decides
                # for the Planes tab's apply too (route_planes' writer always
                # moves board text off copper, as route.py's does).
                'move_copper_text': self.move_text_check.GetValue(),
                # #424: route_planes.py passes --ripup-blocker-select to
                # create_plane; the shared Basic-tab dropdown must reach the plane
                # engine too or a non-default blocker strategy applies to signal
                # routing only, and plane rip-up silently keeps 'count'.
                'ripup_blocker_select': self.ripup_blocker_select.GetString(
                    self.ripup_blocker_select.GetSelection()),
                # #511 follow-on: both plane call sites read these
                # (planes_gui 'debug_lines'/'verbose') but nothing supplied
                # them, so the shared Basic-tab checkboxes were dead for
                # planes -- found by the same gate sweep the moment its
                # control probe learned the _check suffix.
                'debug_lines': self.debug_lines_check.GetValue(),
                'verbose': self.verbose_check.GetValue(),
            }

        # Deferred: the AI tab is created after the Planes tab, but this
        # is only called on button click.
        get_ai_params = self._ai_params

        return PlanesTab(
            self.notebook,
            self.pcb_data,
            self.board_filename,
            get_shared_params=get_shared_params,
            on_planes_complete=self._on_tab_operation_complete,
            get_connectivity_check=self._get_connectivity_check_fn,
            append_log=self._append_log,
            # refresh_from_board does sync + connectivity recheck + panel
            # refresh, which is what the Planes tab needs after apply so
            # that "hide connected" picks up newly-zoned nets like GND.
            # _sync_pcb_data_from_board alone clears the cache but never
            # re-runs the check or refreshes panels.
            sync_pcb_data_callback=self.refresh_from_board,
            get_ai_params=get_ai_params
        )

    def _create_ai_tab(self):
        """Create the Auto tab: a nested notebook hosting, left to right,
        "Autorouter" (autoroute.py run on a snapshot of the board), "AI
        Routing" (the AI-skills tab, issue #40 - route-only by design), "AI
        Placement" (Claude-driven placement runs) and "Labels" (Beautify
        Labels). Returns the container panel; sets self.autoroute_tab /
        self.ai_tab / self.placement_tab / self.labels_tab / self.ai_notebook."""
        from .ai_gui import AITab
        from .placement_gui import PlacementTab
        from .labels_gui import LabelsTab
        from .autoroute_gui import AutorouteTab

        container = wx.Panel(self.notebook)
        sizer = wx.BoxSizer(wx.VERTICAL)
        self.ai_notebook = wx.Notebook(container)
        self.autoroute_tab = AutorouteTab(
            self.ai_notebook,
            self.board_filename,
            on_complete=self._on_tab_operation_complete,
            append_log=self._append_log,
            sync_pcb_data_callback=self._sync_pcb_data_from_board,
            get_fix_drc=lambda: self.fix_drc_check.GetValue(),
            get_bus_python=self._bus_python,
        )
        self.ai_notebook.AddPage(self.autoroute_tab, AUTO_SUBTABS[0])
        self.ai_tab = AITab(
            self.ai_notebook,
            self.board_filename,
            log_callback=self._append_log,
            routing_dialog=self,
        )
        self.ai_notebook.AddPage(self.ai_tab, AUTO_SUBTABS[1])
        self.placement_tab = PlacementTab(
            self.ai_notebook,
            self.pcb_data,
            self.board_filename,
            on_complete=self._on_tab_operation_complete,
            append_log=self._append_log,
            sync_pcb_data_callback=self._sync_pcb_data_from_board,
            get_fix_drc=lambda: self.fix_drc_check.GetValue(),
        )
        self.ai_notebook.AddPage(self.placement_tab, AUTO_SUBTABS[2])
        self.labels_tab = LabelsTab(
            self.ai_notebook,
            self.pcb_data,
            self.board_filename,
            on_complete=self._on_tab_operation_complete,
            append_log=self._append_log,
            sync_pcb_data_callback=self._sync_pcb_data_from_board,
        )
        self.ai_notebook.AddPage(self.labels_tab, AUTO_SUBTABS[3])
        sizer.Add(self.ai_notebook, 1, wx.EXPAND)
        container.SetSizer(sizer)
        return container

    def _ai_params(self):
        """The AI tab's backend/model/effort selection, for the other tabs'
        'Ask AI' buttons (passed to ai_gui.run_skill_dialog)."""
        return {
            'backend': self.ai_tab.get_backend_value(),
            'model': self.ai_tab.get_model_value(),
            'effort': self.ai_tab.get_effort_value(),
        }

    def _create_differential_tab(self):
        """Create the Differential tab for differential pair routing."""
        from .differential_gui import DifferentialTab

        def get_shared_params():
            return {
                'track_width': self._effective_track_width(),
                'clearance': self._effective_clearance(),
                'via_size': self._effective_via_size(),
                'via_from_class': not (self.via_size_check.GetValue()
                                        or self.via_drill_check.GetValue()),
                'via_drill': self._effective_via_drill(),
                # Shared across all tabs: the single "Fix DRC settings after
                # routing" toggle lives on the Basic tab (issue #160).
                'fix_drc_settings': self.fix_drc_check.GetValue(),
                # #581: one via-in-pad policy for every step (Basic tab).
                'same_net_pad_clearance': self._same_net_pad_clearance_value(),
            }

        def get_routing_config():
            """Get full routing configuration from the main dialog.

            #511: delegate to the single-ended builder so the Differential tab
            inherits EVERY Basic/Advanced-tab knob and cannot drift again. This
            closure used to hand-maintain a ~30-key subset that had fallen 53
            keys behind _build_routing_config: 25 same-named controls (crossing
            penalty, the MPS ordering toggles, proximity/attraction costs,
            length/time-match tolerances, ...) plus a dozen more
            behind differently-named controls (keepout, length_match_groups,
            time_matching, schematic_dir, direction, swappable nets, ...) were
            silently ignored for diff pairs while route_diff.py passed all of
            them on the CLI (#486 coplanar_gap, #489 add_teardrops and #424
            ripup_blocker_select were earlier one-off instances of the same
            drift). Keys the diff tab owns (impedance, diff_pair_width/gap,
            geometry, polarity swaps) still win: the caller merges
            {**this, **DifferentialTab.get_config()} with the diff keys last.
            'nets' is inert here -- pair net names are passed to the engine
            positionally -- so the Basic-tab net selection is not consulted.
            """
            return self._build_routing_config([], self._get_selected_layers())

        def sync_pcb_data():
            """Sync pcb_data from board after routing and clear connectivity cache."""
            self._sync_pcb_data_from_board()
            self._connectivity_cache = {}

        self.differential_tab = DifferentialTab(
            self.notebook,
            self.pcb_data,
            self.board_filename,
            get_shared_params=get_shared_params,
            get_connectivity_check=self._get_connectivity_check_fn,
            get_routing_config=get_routing_config,
            append_log=self._append_log,
            sync_pcb_data_callback=sync_pcb_data,
            # Deferred: the AI tab is created after this tab, but the
            # callback only fires on button click.
            get_ai_params=self._ai_params
        )
        # Wire the Differential tab's "Hide short routes" to the Basic net list:
        # short (deferred) pairs stay visible there under "Hide differential" so
        # they get routed single-ended, and toggling it refreshes that list.
        self.net_panel.set_short_net_filter(
            self.differential_tab.get_short_pair_net_ids,
            self.differential_tab.is_hide_short_enabled)
        self.differential_tab.on_hide_short_changed = lambda: self.net_panel.refresh()
        return self.differential_tab

    def _create_advanced_tab(self):
        """Create the Advanced tab with swappable nets on left, parameters+options on right."""
        panel = wx.Panel(self.notebook)
        # GridSizer for the same reason as the Basic tab — see _create_config_tab.
        main_sizer = wx.GridSizer(rows=1, cols=2, hgap=0, vgap=0)

        # Left side: Swappable nets selection
        left_sizer = self._create_swappable_nets_panel(panel)
        main_sizer.Add(left_sizer, 0, wx.EXPAND | wx.ALL, 5)

        # Right side: Advanced parameters and options
        right_sizer = wx.BoxSizer(wx.VERTICAL)
        right_sizer.Add(self._create_advanced_parameters_panel(panel), 1, wx.EXPAND | wx.BOTTOM, 5)
        right_sizer.Add(self._create_options_panel(panel), 1, wx.EXPAND)
        main_sizer.Add(right_sizer, 0, wx.EXPAND | wx.ALL, 5)

        panel.SetSizer(main_sizer)

        return panel

    def _create_swappable_nets_panel(self, panel):
        """Create the swappable nets selection panel (left side of Advanced tab)."""
        swap_box = wx.StaticBox(panel, label="Swappable Nets")
        swap_sizer = wx.StaticBoxSizer(swap_box, wx.VERTICAL)

        # Use shared NetSelectionPanel
        self.swappable_net_panel = NetSelectionPanel(
            panel, self.pcb_data,
            instructions="Select nets that can swap targets ...",
            hide_label="Hide connected",
            hide_tooltip="Hide nets that are already fully connected",
            show_hide_checkbox=True,
            show_component_filter=True,
            show_component_dropdown=True,
            min_pads_for_dropdown=3
        )
        swap_sizer.Add(self.swappable_net_panel, 1, wx.EXPAND | wx.ALL, 5)

        # Schematic update options
        self.update_schematic_check = wx.CheckBox(panel, label="Update schematic with swaps")
        self.update_schematic_check.SetToolTip("Update .kicad_sch files with pin swap changes")
        self.update_schematic_check.Bind(wx.EVT_CHECKBOX, self._on_update_schematic_changed)
        swap_sizer.Add(self.update_schematic_check, 0, wx.ALL, 5)

        dir_sizer = wx.BoxSizer(wx.HORIZONTAL)
        dir_sizer.Add(wx.StaticText(panel, label="Schematic dir.:"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.schematic_dir_ctrl = wx.TextCtrl(panel)
        self.schematic_dir_ctrl.SetValue(os.path.dirname(self.board_filename))
        self.schematic_dir_ctrl.SetToolTip("Directory containing .kicad_sch files")
        self.schematic_dir_ctrl.Enable(False)
        dir_sizer.Add(self.schematic_dir_ctrl, 1, wx.EXPAND | wx.RIGHT, 5)
        self.browse_schematic_btn = wx.Button(panel, label="...")
        self.browse_schematic_btn.SetToolTip("Browse for schematic directory")
        self.browse_schematic_btn.Bind(wx.EVT_BUTTON, self._on_browse_schematic_dir)
        self.browse_schematic_btn.Enable(False)
        dir_sizer.Add(self.browse_schematic_btn, 0)
        swap_sizer.Add(dir_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        return swap_sizer

    def _create_advanced_parameters_panel(self, panel):
        """Create the advanced parameters panel (right side of Advanced tab)."""
        param_box = wx.StaticBox(panel, label="Parameters")
        param_box_sizer = wx.StaticBoxSizer(param_box, wx.VERTICAL)
        param_scroll = wx.ScrolledWindow(panel, style=wx.VSCROLL)
        param_scroll.SetScrollRate(0, 10)
        param_inner = wx.BoxSizer(wx.VERTICAL)

        # Advanced parameters grid
        param_grid = wx.FlexGridSizer(cols=2, hgap=10, vgap=5)
        param_grid.AddGrowableCol(1)
        self._add_advanced_parameters(param_scroll, param_grid)
        param_inner.Add(param_grid, 0, wx.EXPAND | wx.ALL, 5)

        param_scroll.SetSizer(param_inner)
        param_box_sizer.Add(param_scroll, 1, wx.EXPAND)
        return param_box_sizer


    def _on_edge_clearance_check(self, event):
        """Handle edge clearance checkbox change."""
        self.board_edge_clearance.Enable(self.edge_clearance_check.GetValue())

    def _on_param_override_check(self, event):
        """Enable/disable the paired geometry spinctrl for whichever override
        checkbox fired (#439). Checking a box == the CLI passing that flag."""
        chk = event.GetEventObject()
        for name in ('track_width', 'clearance', 'via_size', 'via_drill',
                     'hole_to_hole_clearance'):
            if getattr(self, name + '_check', None) is chk:
                getattr(self, name).Enable(chk.GetValue())
                break
        event.Skip()

    def _on_main_tab_changed(self, event):
        """Handle main notebook tab change - validate settings when switching tabs."""
        event.Skip()  # Allow normal tab switching

        # Switching to the Route tab: refresh the net list so short (deferred)
        # pairs reflect the current Differential-tab params/toggle. By page,
        # never by index: the Auto tab sits before it.
        sel = event.GetSelection()
        if (getattr(self, 'route_page', None) is not None and sel >= 0
                and self.notebook.GetPage(sel) is self.route_page
                and getattr(self, 'differential_tab', None)):
            self.net_panel.refresh()

        # (Planes tab needs no cross-validation since #562: its repair
        # panel is gone -- the route step's finalize owns repair widths.)

        # The Bus tab lists the buses the first time it is shown.
        if (getattr(self, 'bus_tab', None) is not None and sel >= 0
                and self.notebook.GetPage(sel) is self.bus_tab):
            self.bus_tab.on_shown()

    def _on_update_schematic_changed(self, event):
        """Handle update schematic checkbox change."""
        enabled = self.update_schematic_check.GetValue()
        self.schematic_dir_ctrl.Enable(enabled)
        self.browse_schematic_btn.Enable(enabled)

    def _on_browse_schematic_dir(self, event):
        """Browse for schematic directory."""
        default_path = self.schematic_dir_ctrl.GetValue() or os.path.dirname(self.board_filename)
        dlg = wx.DirDialog(self, "Select Schematic Directory",
                           defaultPath=default_path,
                           style=wx.DD_DEFAULT_STYLE | wx.DD_DIR_MUST_EXIST)
        if dlg.ShowModal() == wx.ID_OK:
            self.schematic_dir_ctrl.SetValue(dlg.GetPath())
        dlg.Destroy()

    def _get_swappable_nets(self):
        """Get list of selected swappable net names."""
        return self.swappable_net_panel.get_selected_nets()

    def _parse_length_match_groups(self):
        """Parse length match groups from the text control."""
        text = self.length_match_groups_ctrl.GetValue().strip()
        if not text:
            return None
        # Split by comma to get separate groups, each group has space-separated patterns
        groups = []
        for group_text in text.split(','):
            # _split_net_list, not split(): net names may contain spaces (#493)
            patterns = _split_net_list(group_text)
            if patterns:
                groups.append(patterns)
        return groups if groups else None

    def _load_nets_immediate(self):
        """Load net names from PCB data (fast, no connectivity check)."""
        # The NetSelectionPanel loads nets automatically, but we need to store
        # the list for connectivity checking
        self.all_nets = []

        from net_queries import multipad_unconnected_to_route
        multipad_nc = multipad_unconnected_to_route(self.pcb_data)
        for net_id, net in self.pcb_data.nets.items():
            name = net.name
            if not name:
                continue
            # Skip no-connect nets, except the multi-pad ones nothing joins
            # (#1405), which the CLI wildcard routes
            if name.lower().startswith('unconnected-') and name not in multipad_nc:
                continue
            # Skip nets with fewer than 2 pads
            if len(net.pads) < 2:
                continue
            self.all_nets.append((name, net_id))

        # Sort by name
        self.all_nets.sort(key=lambda x: x[0].lower())

        # Update the net panel's all_nets list to match our filtered list
        self.net_panel.all_nets = self.all_nets
        self.net_panel.refresh()
        self.status_text.SetLabel("Loading...")

    def _deferred_init(self):
        """Run after dialog is shown: sync board and check connectivity."""
        # Set up connectivity check function on the net panel
        # This function returns True if a net should be hidden (i.e., is connected)
        def is_connected(net_id):
            if net_id in self._connectivity_cache:
                return self._connectivity_cache[net_id]
            is_conn = self._is_net_connected(net_id)
            self._connectivity_cache[net_id] = is_conn
            return is_conn

        self.net_panel.set_check_function(is_connected)
        self.swappable_net_panel.set_check_function(is_connected)
        self.differential_tab.pair_panel.set_check_function(is_connected)

        # Restore saved settings if available, otherwise use defaults
        if self._saved_settings:
            restore_dialog_settings(self, self._saved_settings)
        else:
            # Enable hide checkbox by default on Basic tab only
            if self.net_panel.hide_check:
                self.net_panel.hide_check.SetValue(True)

        # #581: surface the board's PERSISTED same-net pad via clearance (a
        # CLI chain step recorded it in the .kicad_pro) in the Basic-tab
        # controls, so a GUI session on that board honors the constraint by
        # default instead of silently reverting to via-in-pad. Runs after the
        # settings restore -- the board's recorded constraint outranks a stale
        # per-user habit; the user can still re-check the box to override.
        try:
            from protected_nets import (read_same_net_pad_clearance,
                                        pro_path_for_board)
            _rec581 = read_same_net_pad_clearance(
                pro_path_for_board(self.board_filename or ""))
            if _rec581 > 0:
                self.via_in_pad_check.SetValue(False)
                self.same_net_pad_clearance.SetValue(_rec581)
                self.same_net_pad_clearance.Enable(True)
        except Exception:
            pass

        # Pre-check nets the user selected in the PCB editor. This overrides any
        # restored/default net selection so the KiCad selection takes priority.
        self._apply_preselected_nets()

        # Apply board-level minimum constraints if checkbox is enabled
        self._apply_board_minimums_to_controls()

        # Do initial refresh
        self.refresh_from_board()

    def _apply_preselected_nets(self):
        """Pre-check the nets the user selected in the PCB editor.

        Applies the selection to every net-based tab (Basic routing, Fanout,
        Planes) and to differential pairs whose nets are selected. Does nothing
        when no nets were selected, leaving restored/default behaviour intact.
        """
        if not self._preselected_nets:
            return

        names = self._preselected_nets

        # Show selected nets even if they are already routed, so the user can
        # see exactly what was carried over from their KiCad selection.
        if self.net_panel.hide_check:
            self.net_panel.hide_check.SetValue(False)

        self.net_panel.set_selected_nets(names)
        self.fanout_tab.net_panel.set_selected_nets(names)
        self.planes_tab.net_panel.set_selected_nets(names)
        self.differential_tab.pair_panel.set_selected_pairs_by_net(names)

    def refresh_from_board(self):
        """Refresh pcb_data from the current board state.

        Call this when re-showing the dialog after the user has made
        changes in KiCad.
        """
        # Save current selections from all net panels BEFORE any refresh
        # Use _checked_nets directly to preserve restored settings (don't sync from visible items)
        saved_selections = {
            'net_panel': set(self.net_panel._checked_nets),
            'swappable_net_panel': set(self.swappable_net_panel._checked_nets),
            'fanout_tab': set(self.fanout_tab.net_panel._checked_nets),
            'planes_tab': set(self.planes_tab.net_panel._checked_nets),
        }
        # DiffPairSelectionPanel uses _checked_pairs, not _checked_nets
        saved_diff_pairs = set(self.differential_tab.pair_panel._checked_pairs)

        # Sync pcb_data with pcbnew's in-memory board state
        # Skip on initial load since pcb_data was built directly from pcbnew
        if self._initial_load:
            self._initial_load = False
        else:
            self.status_text.SetLabel("Syncing with board...")
            wx.Yield()
            self._sync_pcb_data_from_board()

        # Run connectivity check with progress
        self._check_connectivity_with_progress()

        # Restore selections to each panel before refreshing
        self.net_panel._checked_nets = saved_selections['net_panel']
        self.swappable_net_panel._checked_nets = saved_selections['swappable_net_panel']
        self.fanout_tab.net_panel._checked_nets = saved_selections['fanout_tab']
        self.planes_tab.net_panel._checked_nets = saved_selections['planes_tab']
        self.differential_tab.pair_panel._checked_pairs = saved_diff_pairs

        # Refresh all net panels (skip syncing from visible to preserve restored selections)
        self.net_panel.refresh(sync_from_visible=False)
        self.swappable_net_panel.refresh(sync_from_visible=False)
        self.differential_tab.pair_panel.refresh(sync_from_visible=False)
        self.fanout_tab.net_panel.refresh(sync_from_visible=False)
        self.planes_tab.net_panel.refresh(sync_from_visible=False)

        # Update status bar and progress text
        self._update_status_bar()

        # Log per-net health warnings (bad outline parse / off-board pads / <2
        # on-board pads) to the LOG TAB at load time. stdout isn't redirected to
        # the log here (only during routing), so write via _append_log directly;
        # \033[93m renders yellow.
        try:
            from net_queries import log_net_health
            def _log(msg):
                self._append_log("\033[93m" + msg + "\033[0m\n")
            nu, no, npars = log_net_health(self.pcb_data, log=_log)
            if nu or no or npars:
                _log(f"[NET HEALTH] {nu} unroutable (<2 on-board pads), "
                     f"{no} net(s) with off-board pads, {npars} parse warning(s).")
        except Exception as _e:
            self._append_log(f"[NET HEALTH] check failed: {_e}\n")

    def _is_net_connected(self, net_id):
        """Check if a net is already fully connected using check_connected logic."""
        try:
            from check_connected import check_net_connectivity

            net_segments = [s for s in self.pcb_data.segments if s.net_id == net_id]
            net_vias = [v for v in self.pcb_data.vias if v.net_id == net_id]
            net_pads = self.pcb_data.pads_by_net.get(net_id, [])
            net_zones = [z for z in self.pcb_data.zones if z.net_id == net_id]

            # Need at least 2 pads to be a routable net
            if len(net_pads) < 2:
                return True  # Nothing to route

            # No segments means not connected (unless connected via zones)
            if len(net_segments) == 0 and len(net_zones) == 0:
                return False

            # pcb_data enables the fill-COMPONENT-aware zone credit
            # (validator parity): without it a pinched pour island graded
            # plane-connected here while KiCad DRC showed it open, so
            # "hide connected" hid a genuinely broken net.
            result = check_net_connectivity(
                net_id, net_segments, net_vias, net_pads, net_zones,
                tolerance=0.02, pcb_data=self.pcb_data
            )

            return result['connected']
        except Exception as e:
            import traceback
            traceback.print_exc()
            return False

    def _check_connectivity_with_progress(self, bar=True):
        """Check connectivity for all nets with progress display. BAR False:
        after a run, whose bar stands where the run left it."""
        # Check which nets need connectivity check (not in cache)
        uncached_nets = [(name, net_id) for name, net_id in self.all_nets
                         if net_id not in self._connectivity_cache]

        if uncached_nets:
            if bar:
                self.progress_bar.SetRange(len(uncached_nets))
                self.progress_bar.SetValue(0)

            shown = 0.0
            for i, (name, net_id) in enumerate(uncached_nets):
                is_connected = self._is_net_connected(net_id)
                self._connectivity_cache[net_id] = is_connected

                # (the window's turn, twenty times a second at most: one a net took longer than the check)
                if time.monotonic() - shown < 0.05 and i + 1 < len(uncached_nets):
                    continue
                shown = time.monotonic()
                if bar:
                    self.progress_bar.SetValue(i + 1)
                self.status_text.SetLabel(f"Checking connectivity... {i + 1}/{len(uncached_nets)}")
                wx.Yield()

        # Note: Don't refresh here - caller (refresh_from_board) will do it
        # after restoring selections
        if bar:
            self.progress_bar.SetValue(0)

    def _update_net_list(self):
        """Update the net list - delegates to panel and updates status."""
        self.net_panel.refresh()
        self.swappable_net_panel.refresh()
        self.differential_tab.pair_panel.refresh()
        self.fanout_tab.net_panel.refresh()
        self.planes_tab.net_panel.refresh()

        # Update status bar and progress text
        self._update_status_bar()

    def _update_status_bar(self):
        """Update the status bar with net counts."""
        total_nets = len(self.all_nets)
        connected_count = sum(1 for v in self._connectivity_cache.values() if v)
        remaining = total_nets - connected_count
        selected_count = len(self.net_panel.get_selected_nets())

        # Update bottom status bar
        self.status_bar.SetLabel(
            f"Total: {total_nets}  |  Connected: {connected_count}  |  "
            f"To route: {remaining}  |  Selected: {selected_count}"
        )

        # Update progress text (simplified)
        self.status_text.SetLabel(f"Ready - {selected_count} nets selected to route")

    def _on_clear_log(self, event):
        """Clear the log text control."""
        self.log_text.Clear()

    def _get_connectivity_check_fn(self):
        """Return a function to check if a net is connected.

        Used as callback by Fanout, Planes, and Differential tabs.
        """
        def is_connected(net_id):
            if net_id in self._connectivity_cache:
                return self._connectivity_cache[net_id]
            is_conn = self._is_net_connected(net_id)
            self._connectivity_cache[net_id] = is_conn
            return is_conn
        return is_connected

    def _on_tab_operation_complete(self, affected_nets=None):
        """Handle completion of tab operations (fanout, planes, etc.).

        Syncs board data, refreshes connectivity cache, and updates net lists.
        If `affected_nets` is provided, those nets' cached connectivity
        results are dropped first so they're re-checked (otherwise nets that
        were "disconnected" before the operation would stay flagged that way
        in the cache even after the operation connected them).
        """
        self._sync_pcb_data_from_board()
        if affected_nets:
            name_to_id = {net.name: net.net_id for net in self.pcb_data.nets.values()}
            for name in affected_nets:
                net_id = name_to_id.get(name)
                if net_id is not None:
                    self._connectivity_cache.pop(net_id, None)
        self._check_connectivity_with_progress()
        self._update_net_list()

    def _reset_all_settings(self):
        """Reset all settings to defaults, clear log, and uncheck all selections."""
        # Clear log
        self.log_text.Clear()

        # Clear all net selections
        self.net_panel._checked_nets = set()
        self.swappable_net_panel._checked_nets = set()
        self.fanout_tab.net_panel._checked_nets = set()
        self.planes_tab.net_panel._checked_nets = set()
        self.differential_tab.pair_panel._checked_pairs = set()

        self.reset_params_to_defaults()

    def reset_cap_params_to_defaults(self):
        """Reset ONLY the BGA panel's "Cap Placement (advanced)" knobs (#772).

        Separate from reset_params_to_defaults because the plan executor
        deliberately SKIPS the full per-step reset for an `optimize_caps` step
        -- it must inherit the preceding fanout's clearance / grid / via, see
        ai_plan._next_step -- while still needing the CAP knobs at the CLI
        defaults when the step names any of them.

        BGAOptionsPanel.CAP_PARAM_DEFAULTS is the single table; the full reset
        delegates here rather than keeping a second copy, which is the shape
        #772 exists to remove.
        """
        opts = getattr(getattr(self, 'fanout_tab', None), 'bga_options', None)
        if opts is None:
            return
        for _name, _val in getattr(type(opts), 'CAP_PARAM_DEFAULTS', ()):
            _ctl = getattr(opts, _name, None)
            if _ctl is not None:
                try:
                    _ctl.SetValue(_val)
                except Exception:
                    pass

    def reset_params_to_defaults(self):
        """Reset every routing PARAMETER control to routing_defaults --
        selections and the log untouched. The plan executor calls this
        before each step (when 'reset other options' is on) so a plan run
        starts from CLI-default-equivalent state instead of inheriting
        stale session tweaks (the add_gnd_vias leak, generalized)."""
        # Tab option panels too -- these are OUTSIDE the dialog's own
        # controls and were the actual leak vector (planes add_gnd_vias).
        # Best-effort with hasattr guards: a missing control just keeps its
        # state (and the plan-side absent-means-off rules still apply).
        try:
            _po = self.planes_tab.create_options
            if hasattr(_po, 'thermal_relief'):
                _po.thermal_relief.SetValue(False)
            if hasattr(_po, 'thermal_vias'):
                import routing_defaults as _rd
                _po.thermal_vias.SetValue(_rd.THERMAL_VIAS)
            if hasattr(_po, 'zone_clearance_check'):
                # Default = unchecked = follow routed clearance (the
                # ottercast sealed-field fix); a plan's explicit
                # zone_clearance param checks it (override convention).
                _po.zone_clearance_check.SetValue(False)
                if hasattr(_po, 'zone_clearance'):
                    _po.zone_clearance.SetValue(defaults.PLANE_ZONE_CLEARANCE)
                    _po.zone_clearance.Enable(False)
            if hasattr(_po, 'stitch_vias'):
                _po.stitch_vias.SetValue(False)
            if hasattr(_po, 'stitch_pitch'):
                _po.stitch_pitch.SetValue(defaults.STITCH_PITCH)
            if hasattr(_po, 'stitch_edge_fence'):
                _po.stitch_edge_fence.SetValue(False)
            if hasattr(_po, 'stitch_fence_pitch'):
                _po.stitch_fence_pitch.SetValue(0.0)  # 0 = follow lattice pitch
            if hasattr(_po, 'stitch_inset'):
                _po.stitch_inset.SetValue(0.0)        # 0 = auto
            if hasattr(_po, 'stitch_max_freq'):
                _po.stitch_max_freq.SetValue(0.0)     # 0 = off
            if hasattr(_po, 'add_gnd_vias_check'):
                _po.add_gnd_vias_check.SetValue(False)
            if hasattr(_po, 'gnd_via_distance'):
                _po.gnd_via_distance.SetValue(defaults.GND_VIA_DISTANCE)
            if hasattr(_po, 'gnd_via_net'):
                _po.gnd_via_net.SetValue(defaults.GND_VIA_NET)
            # route_planes.py's argparse defaults for --min-thickness,
            # --plane-max-iterations and --voronoi-seed-interval.
            if hasattr(_po, 'min_thickness'):
                _po.min_thickness.SetValue(defaults.PLANE_MIN_THICKNESS)
            if hasattr(_po, 'plane_max_iterations'):
                _po.plane_max_iterations.SetValue(defaults.MAX_ITERATIONS)
            if hasattr(_po, 'voronoi_seed_interval'):
                _po.voronoi_seed_interval.SetValue(defaults.VORONOI_SEED_INTERVAL)
            if hasattr(_po, 'thermal_pad_min'):           # --thermal-pad-min (#1975)
                _po.thermal_pad_min.SetValue(defaults.THERMAL_PAD_MIN_MM)
            # --skip-existing-zones is a store_true switch: off, so a step
            # without it REPLACES a net's existing pour, as route_planes does.
            if hasattr(_po, 'skip_existing_zones'):
                _po.skip_existing_zones.SetValue(False)
        except Exception:
            pass
        # #581: the via-in-pad policy controls live on the Basic tab now
        # (moved from the planes tab). Default ON = -1.0 (CLI parity).
        try:
            self.via_in_pad_check.SetValue(True)
            self.same_net_pad_clearance.SetValue(defaults.CLEARANCE)
            self.same_net_pad_clearance.Enable(False)
        except Exception:
            pass
        try:
            self.labels_tab.labels_options.reset_to_defaults()
        except Exception:
            pass
        try:
            self.autoroute_tab.reset_to_defaults()
        except Exception:
            pass
        try:
            # The Bus tab's run options (its BusOptionsPanel), each to
            # route_bus.py's own default, so a plan step that omits one runs
            # the CLI's: k, inproc, pack, fanout_track_width_check (unticked:
            # the lanes' track).
            _bo = self.bus_tab.options
            for _name, _val in (('k', 0), ('inproc', False), ('pack', False),
                                ('fanout_track_width_check', False)):
                getattr(_bo, _name).SetValue(_val)
            _bo.fanout_track_width.Enable(False)
        except Exception:
            pass
        try:
            _ft = self.fanout_tab
            # The option controls live on the bga_options / qfn_options
            # PANELS, not the tab -- a tab-only getattr silently skipped
            # every one of these resets (found wiring #424's plane_drop).
            _holders = [h for h in (_ft, getattr(_ft, 'bga_options', None),
                                    getattr(_ft, 'qfn_options', None))
                        if h is not None]

            def _fctl(name):
                for _h in _holders:
                    _c = getattr(_h, name, None)
                    if _c is not None:
                        return _c
                return None

            for _name, _val in (
                    ('exit_margin', defaults.BGA_EXIT_MARGIN),
                    ('extension', defaults.QFN_EXTENSION),
                    ('differential_check', False),
                    ('force_escape', False),
                    ('rebalance_escape', False),
                    ('check_previous', False),
                    ('no_inner_top', False),
                    ('optimize_caps', False),
                    ('underpad_escape', False),
                    ('allow_via_in_pad', False),
                    ('plane_drop', True),    # #424 drops: default ON
                    ('plane_net_layers_ctrl', ''),   # future-pour decl, empty
                    ('immovable_refs', ''),          # #1521: none held
                    # bga_fanout --diff-pairs / --diff-pair-gap: no coupling,
                    # the CLI's default gap.
                    ('diff_pair_patterns_ctrl', ''),
                    ('bga_diff_pair_gap', defaults.BGA_DIFF_PAIR_GAP)):
                _ctl = _fctl(_name)
                if _ctl is not None:
                    try:
                        _ctl.SetValue(_val)
                    except Exception:
                        pass
            # Item 0 of each is the CLI default: escape method 'auto',
            # bga_fanout's --primary-escape 'horizontal' (the RadioBox), and
            # qfn_fanout's omitted --layer (the part's mounted layer).
            for _name in ('escape_method_choice', 'escape_direction',
                          'qfn_layer'):
                _ctl = _fctl(_name)
                if _ctl is not None:
                    try:
                        _ctl.SetSelection(0)
                    except Exception:
                        pass
            # #772: the eleven "Cap Placement (advanced)" knobs. Only THREE
            # were ever reset here -- optimize_caps above, plus
            # cap_allow_rotation and cap_max_passes, which have moved into
            # the shared table. The other nine -- capture radius, near
            # margin, search step, max displacement, displacement cap,
            # growth, board-edge margin, movable prefix, and #742's default
            # via size -- were not, so an
            # interactive tweak or a restored session setting survived
            # every plan step. CLAUDE.md: "add it to
            # reset_params_to_defaults ... or the param leaks between
            # steps". Delegated so the table has exactly one home.
            self.reset_cap_params_to_defaults()
            # #381 D7: QFN width/clearance controls live on qfn_options; reset
            # them to the QFN-tuned defaults so a plan step doesn't inherit a
            # prior step's value (the plan executor resets through here).
            _qo = getattr(_ft, 'qfn_options', None)
            if _qo is not None:
                for _n, _v in (('qfn_track_width', defaults.QFN_TRACK_WIDTH),
                               ('qfn_clearance', defaults.QFN_CLEARANCE),
                               # #1328: unchecked = the board's Default class,
                               # qfn_fanout.py's omitted --clearance.
                               ('qfn_clearance_check', False)):
                    _ctl = getattr(_qo, _n, None)
                    if _ctl is not None:
                        try:
                            _ctl.SetValue(_v)
                        except Exception:
                            pass
                if getattr(_qo, 'qfn_clearance', None) is not None:
                    _qo.qfn_clearance.Enable(False)
                # The QFN lattice option (experimental): off, no partners,
                # its own escalation default (item 0, 'off'), no cap room --
                # qfn_lattice.py's omitted flags.
                for _n, _v in (('qfn_lattice', False), ('lattice_partners', ''),
                               ('lattice_cap_room', False)):
                    _ctl = getattr(_qo, _n, None)
                    if _ctl is not None:
                        try:
                            _ctl.SetValue(_v)
                        except Exception:
                            pass
                if getattr(_qo, 'lattice_escalation', None) is not None:
                    _qo.lattice_escalation.SetSelection(0)
                if hasattr(_qo, 'sync_lattice_enables'):
                    _qo.sync_lattice_enables()
        except Exception:
            pass
        try:
            _dt = self.differential_tab
            if hasattr(_dt, 'diff_pair_width'):
                _dt.diff_pair_width.SetValue(defaults.DIFF_PAIR_WIDTH)
            if hasattr(_dt, 'diff_pair_gap'):
                _dt.diff_pair_gap.SetValue(defaults.DIFF_PAIR_GAP)
            # route_diff.py without --impedance: 0 = off
            if hasattr(_dt, 'diff_impedance'):
                _dt.diff_impedance.SetValue(0.0)
            if hasattr(_dt, 'impedance_declare_only'):
                _dt.impedance_declare_only.SetValue(False)
        except Exception:
            pass
        # Reset basic parameters to defaults
        self.track_width.SetValue(defaults.TRACK_WIDTH)
        self.clearance.SetValue(defaults.CLEARANCE)
        self.via_size.SetValue(defaults.VIA_SIZE)
        self.via_drill.SetValue(defaults.VIA_DRILL)
        self.grid_step.SetValue(defaults.GRID_STEP)
        self.via_cost.SetValue(defaults.VIA_COST)
        self.max_ripup.SetValue(defaults.MAX_RIPUP)
        self.ripup_abandon_metric.SetStringSelection(defaults.RIPUP_ABANDON_METRIC)
        self.ripup_blocker_select.SetStringSelection(defaults.RIPUP_BLOCKER_SELECT)

        # Reset layer selections (select all copper layers by default)
        for layer, cb in self.layer_checks.items():
            cb.SetValue(True)

        # Reset basic options
        self.enable_layer_switch.SetValue(True)
        self.move_text_check.SetValue(True)
        self.add_teardrops_check.SetValue(False)  # match creation default + CLI (--add-teardrops off)
        # #856: severity relaxation is opt-in per step (CLI --relax-drc-severities off).
        self.relax_drc_severities_check.SetValue(False)
        # #857/#530: the CLI defaults, from the one place they live.
        self.fab_tier.SetStringSelection(defaults.FAB_TIER)
        self.escalation.SetStringSelection(defaults.ESCALATION)
        # #530: no class ceiling unless a plan asks (clearance_ceiling param).
        self.clearance_ceiling_check.SetValue(False)
        self.power_nets_ctrl.SetValue("")
        self.power_widths_ctrl.SetValue("")
        self.no_bga_zones_ctrl.SetValue("")  # empty == CLI default (None: keep BGA zones)
        self.via_span.SetValue("")  # empty == CLI default (None: through vias)
        self.via_span_type.SetSelection(0)
        self.via_span_escape.SetSelection(0)
        self.rip_existing_nets_ctrl.SetValue("")
        self.force_reroute.SetValue(False)  # match creation default + CLI (store_true)
        self.layer_costs_ctrl.SetValue("")
        # Not a control: the plan step's raw net globs (see
        # _build_routing_config's net_name_patterns). Reset with the params so
        # an interactive run after a plan cannot inherit a step's globs.
        self._plan_net_globs = None

        # Reset advanced parameters
        self.impedance_check.SetValue(False)
        # int, not 50.0: impedance_value is a wx.SpinCtrl (integer), and on
        # wxPython 4.2 a float raises TypeError. The plan executor CATCHES that
        # and logs "per-step reset skipped", so a hardcoded float silently
        # abandoned every reset from this line onward -- every control below
        # kept the previous step's value. Use the control's own default.
        self.impedance_value.SetValue(defaults.IMPEDANCE_DEFAULT)
        self.impedance_declare_only.SetValue(False)
        self.coplanar_gap.SetValue(defaults.COPLANAR_GAP)
        self.coplanar_nets_ctrl.SetValue("")
        self.max_iterations.SetValue(defaults.MAX_ITERATIONS)
        self.max_probe_iterations.SetValue(defaults.MAX_PROBE_ITERATIONS)
        self.heuristic_weight.SetValue(defaults.HEURISTIC_WEIGHT)
        self.proximity_heuristic_factor.SetValue(defaults.PROXIMITY_HEURISTIC_FACTOR)
        self.turn_cost.SetValue(defaults.TURN_COST)
        self.direction_preference_cost.SetValue(defaults.DIRECTION_PREFERENCE_COST)
        self.ordering_strategy.SetSelection(0)
        self.fab_tier.SetStringSelection(defaults.FAB_TIER)
        self.fab_overrides_path.SetValue("")
        self.bga_proximity_radius.SetValue(defaults.BGA_PROXIMITY_RADIUS)
        self.bga_proximity_cost.SetValue(defaults.BGA_PROXIMITY_COST)
        self.stub_proximity_radius.SetValue(defaults.STUB_PROXIMITY_RADIUS)
        self.stub_proximity_cost.SetValue(defaults.STUB_PROXIMITY_COST)
        self.neckdown_length.SetValue(defaults.NECKDOWN_LENGTH)
        self.neckdown_taper_length.SetValue(defaults.NECKDOWN_TAPER_LENGTH)
        self.power_tap_neckdown_check.SetValue(True)
        self.via_proximity_cost.SetValue(defaults.VIA_PROXIMITY_COST)
        self.track_proximity_distance.SetValue(defaults.TRACK_PROXIMITY_DISTANCE)
        self.track_proximity_cost.SetValue(defaults.TRACK_PROXIMITY_COST)
        self.keep_away.SetValue("")
        self.net_priority.SetValue("")
        # Empty = route.py with no --net-clearances: the net classes' map.
        self.net_clearances_path.SetValue("")
        self.keep_away_free.SetValue(defaults.KEEP_AWAY_FREE)
        self.keep_away_cost.SetValue(defaults.KEEP_AWAY_COST)
        self.vertical_attraction_radius.SetValue(defaults.VERTICAL_ATTRACTION_RADIUS)
        self.vertical_attraction_cost.SetValue(defaults.VERTICAL_ATTRACTION_COST)
        self.ripped_route_avoidance_radius.SetValue(defaults.RIPPED_ROUTE_AVOIDANCE_RADIUS)
        self.ripped_route_avoidance_cost.SetValue(defaults.RIPPED_ROUTE_AVOIDANCE_COST)
        self.routing_clearance_margin.SetValue(defaults.ROUTING_CLEARANCE_MARGIN)
        self.hole_to_hole_clearance.SetValue(defaults.HOLE_TO_HOLE_CLEARANCE)
        self.edge_clearance_check.SetValue(False)
        self.board_edge_clearance.SetValue(defaults.BOARD_EDGE_CLEARANCE)
        self.board_edge_clearance.Enable(False)
        # #439: every geometry-floor override starts UNCHECKED (= use the board's
        # own value) with its spinctrl disabled, matching a fresh CLI invocation.
        # (The edge control's checkbox attr is edge_clearance_check, reset above.)
        for _name in ('track_width', 'clearance', 'via_size', 'via_drill',
                      'hole_to_hole_clearance'):
            getattr(self, _name + '_check').SetValue(False)
            getattr(self, _name).Enable(False)
        self.direction_choice.SetSelection(0)

        # Reset advanced options. mps_*/can_swap default OFF to match the checkbox
        # creation state, the CLI (--mps-*/--can-swap-to-top-layer are store_true),
        # and the engine signature (batch_route defaults all False).
        self.mps_reverse_rounds.SetValue(False)
        self.mps_layer_swap.SetValue(False)
        self.keep_input_copper.SetValue(False)
        self.defer_audits.SetValue(False)
        self.rails_only.SetValue(False)
        self.class_track_widths.SetValue(False)
        self.smoothing.SetValue(True)
        self.mps_segment_intersection.SetValue(False)
        self.no_crossing_layer_check.SetValue(False)
        self.can_swap_to_top.SetValue(False)  # match creation default + CLI/engine (off)
        self.crossing_penalty.SetValue(defaults.CROSSING_PENALTY)
        self.length_match_groups_ctrl.SetValue("")
        self.length_match_tolerance.SetValue(defaults.LENGTH_MATCH_TOLERANCE)
        self.length_match_tolerance_check.SetValue(False)
        self.meander_amplitude.SetValue(defaults.MEANDER_AMPLITUDE)
        self.meander_spacing.SetValue(defaults.MEANDER_SPACING)
        self.time_matching_check.SetValue(defaults.TIME_MATCHING)
        self.time_match_tolerance.SetValue(defaults.TIME_MATCH_TOLERANCE)
        # Guide corridor (#7) and keepout (#27): plan-settable (--guide-corridor
        # / --keepout and their layer/spacing flags), so a step that sets them
        # must not hand them to the next step. Restored to what the
        # constructor sets. The "Clear ... layer after routing" boxes are not
        # plan params (no CLI flag) and stay as the user left them.
        self.guide_corridor_check.SetValue(defaults.GUIDE_CORRIDOR_ENABLED)
        self.guide_corridor_layer_ctrl.SetValue(defaults.GUIDE_CORRIDOR_LAYER)
        self.guide_corridor_spacing_ctrl.SetValue(str(defaults.GUIDE_CORRIDOR_SPACING))
        self.keepout_check.SetValue(defaults.KEEPOUT_ENABLED)
        self.keepout_layer_ctrl.SetValue(defaults.KEEPOUT_LAYER)
        self.mask_keepouts.SetValue(defaults.MASK_KEEPOUTS)
        # "Fix DRC settings after routing" (#160/#693), ticked as the
        # constructor ticks it. A plan replays route.py's per-step semantics:
        # a step without --no-fix-drc-settings writes the DRC floors back, a
        # step with it (manifest_to_plan unticks the box) does not, and the
        # next step starts ticked again.
        self.fix_drc_check.SetValue(True)
        self.debug_lines_check.SetValue(False)
        self.verbose_check.SetValue(False)
        self.skip_routing_check.SetValue(False)
        self.debug_memory_check.SetValue(False)
        self.stats_check.SetValue(False)

        # Reset hide checkboxes
        if self.net_panel.hide_check:
            self.net_panel.hide_check.SetValue(True)
        if self.net_panel.hide_diff_check:
            self.net_panel.hide_diff_check.SetValue(False)
        if self.swappable_net_panel.hide_check:
            self.swappable_net_panel.hide_check.SetValue(False)
        if self.differential_tab.pair_panel.hide_check:
            self.differential_tab.pair_panel.hide_check.SetValue(False)
        if self.fanout_tab.net_panel.hide_check:
            self.fanout_tab.net_panel.hide_check.SetValue(False)
        if self.planes_tab.net_panel.hide_check:
            self.planes_tab.net_panel.hide_check.SetValue(False)

        # Reset filters
        self.net_panel.filter_ctrl.SetValue("")
        self.swappable_net_panel.filter_ctrl.SetValue("")
        self.differential_tab.pair_panel.filter_ctrl.SetValue("")
        self.fanout_tab.net_panel.filter_ctrl.SetValue("")
        self.planes_tab.net_panel.filter_ctrl.SetValue("")

        # Reset AI tab backend/model/effort to defaults
        self.ai_tab.set_backend_value(None)
        self.ai_tab.set_model_value(None)
        self.ai_tab.set_effort_value(None)

        # Reset component filters to "All".
        #
        # #537: this used to clear the dropdown and the programmatic value ONLY
        # inside `if panel.component_dropdown:`, and never touched the Comp
        # Filter TEXT BOX at all. A param the reset misses leaks between plan
        # steps (CLAUDE.md), so a step that set a component filter silently
        # scoped every later step to the same footprint.
        for _panel in (self.net_panel, self.swappable_net_panel,
                       self.differential_tab.pair_panel,
                       self.fanout_tab.net_panel,
                       self.planes_tab.net_panel):
            if getattr(_panel, 'component_dropdown', None):
                _panel.component_dropdown.SetSelection(0)
            if getattr(_panel, 'component_filter_ctrl', None):
                _panel.component_filter_ctrl.SetValue("")
            _panel._component_filter_value = ""
        # Reset the Placement sub-tab's backend/model/effort too
        self.placement_tab.set_backend_value(None)
        self.placement_tab.set_model_value(None)
        self.placement_tab.set_effort_value(None)

        # Reset component dropdowns to "All"
        if self.net_panel.component_dropdown:
            self.net_panel.component_dropdown.SetSelection(0)
            self.net_panel._component_filter_value = ""
        if self.swappable_net_panel.component_dropdown:
            self.swappable_net_panel.component_dropdown.SetSelection(0)
            self.swappable_net_panel._component_filter_value = ""
        if self.differential_tab.pair_panel.component_dropdown:
            self.differential_tab.pair_panel.component_dropdown.SetSelection(0)
            self.differential_tab.pair_panel._component_filter_value = ""
        if self.fanout_tab.net_panel.component_dropdown:
            self.fanout_tab.net_panel.component_dropdown.SetSelection(0)
            self.fanout_tab.net_panel._component_filter_value = ""
        if self.planes_tab.net_panel.component_dropdown:
            self.planes_tab.net_panel.component_dropdown.SetSelection(0)
            self.planes_tab.net_panel._component_filter_value = ""

        # Reset differential tab
        self.differential_tab.diff_pair_width_check.SetValue(False)
        self.differential_tab.diff_pair_width.SetValue(defaults.DIFF_PAIR_WIDTH)
        self.differential_tab.diff_pair_width.Enable(False)
        self.differential_tab.diff_pair_gap_check.SetValue(False)
        self.differential_tab.diff_pair_gap.SetValue(defaults.DIFF_PAIR_GAP)
        self.differential_tab.diff_pair_gap.Enable(False)
        self.differential_tab.min_turning_radius.SetValue(defaults.DIFF_PAIR_MIN_TURNING_RADIUS)
        self.differential_tab.max_setback_angle.SetValue(defaults.DIFF_PAIR_MAX_SETBACK_ANGLE)
        self.differential_tab.max_turn_angle.SetValue(defaults.DIFF_PAIR_MAX_TURN_ANGLE)
        self.differential_tab.chamfer_extra.SetValue(defaults.DIFF_PAIR_CHAMFER_EXTRA)
        # Auto, the CLI's omitted --diff-pair-centerline-setback (None): the
        # override box unticked and the spin back at its default, disabled.
        self.differential_tab.centerline_setback_check.SetValue(False)
        self.differential_tab.centerline_setback.SetValue(
            defaults.DIFF_PAIR_CENTERLINE_SETBACK)
        self.differential_tab.centerline_setback.Enable(False)
        # #381 D3: reset to EMPTY (deny all swaps) to match tab creation and the
        # CLI deny-by-default (#279); '*' here silently widened plan-replay swaps.
        self.differential_tab.polarity_swap_nets_text.SetValue("")
        # #381 D2: diff GND return vias default ON, matching tab creation
        # (differential_gui.py) and the CLI (route_diff.py's negative flag
        # --no-gnd-vias defaults gnd_via_enabled True). Resetting to False here
        # meant every plan-replayed diff step routed without GND return vias --
        # a silent SI regression, since a manifest records nothing when ON.
        self.differential_tab.gnd_via_check.SetValue(True)
        self.differential_tab.intra_match_check.SetValue(False)
        self.differential_tab.diff_pair_intra_lane.SetValue("")     # #1869
        self.differential_tab.impedance_declare_only.SetValue(False)
        self.differential_tab.ac_couple_check.SetValue(False)

        # Reset fanout tab
        self.fanout_tab.fanout_type.SetSelection(0)
        self.fanout_tab._on_type_changed(None)

        # Reset planes tab
        self.planes_tab.assignment_panel.clear_assignments()

        # Reset transparency to default
        self.SetTransparent(240)
        self.about_tab.transparency_slider.SetValue(240)

        # Refresh all net panels
        self._update_net_list()

        # Update status
        self.status_text.SetLabel("Settings reset to defaults")

    def _append_log(self, text):
        """Append text to the log, from any thread.

        A worker's text waits and goes in a few times a second, in one piece:
        an append a printed line filled the window's queue and froze it (see
        gui_utils.WorkerReports). Main-thread callers append DIRECTLY: a
        UI-thread step (the apply phases) blocks the loop, so a CallAfter'd
        append would queue until the step ENDED and the log would arrive in
        one burst. Direct append + the ui_thread_status UI-category pump makes
        it live.
        """
        self._log_waiting.append(text)
        if wx.IsMainThread():
            self._flush_log()
        elif not self._log_due:
            self._log_due = True
            wx.CallAfter(wx.CallLater, 200, self._flush_log)

    def _flush_log(self):
        """Put what waits into the log (main thread)."""
        self._log_due = False
        waiting = []
        while self._log_waiting:
            waiting.append(self._log_waiting.popleft())
        if self and waiting:
            self._do_append_log(''.join(waiting))

    def _do_append_log(self, text):
        """Actually append text to log (must be called on main thread).

        Parses ANSI escape codes and applies corresponding colors.
        """
        # ANSI color code mapping
        ansi_colors = {
            '\033[91m': wx.Colour(220, 50, 50),    # RED
            '\033[92m': wx.Colour(50, 180, 50),    # GREEN
            '\033[93m': wx.Colour(200, 180, 50),   # YELLOW
            '\033[0m': None,                        # RESET
        }

        # Pattern to match ANSI escape codes
        ansi_pattern = re.compile(r'\033\[\d+m')

        # Split text by ANSI codes while keeping track of positions
        parts = ansi_pattern.split(text)
        codes = ansi_pattern.findall(text)

        current_color = None
        for i, part in enumerate(parts):
            if part:
                start_pos = self.log_text.GetLastPosition()
                self.log_text.AppendText(part)
                if current_color:
                    end_pos = self.log_text.GetLastPosition()
                    attr = wx.TextAttr(current_color)
                    self.log_text.SetStyle(start_pos, end_pos, attr)
            # Update color for next part
            if i < len(codes):
                current_color = ansi_colors.get(codes[i])

    def _get_selected_nets(self):
        """Get list of selected net names, including those checked but currently filtered out."""
        return self.net_panel.get_selected_nets()

    def _get_selected_layers(self):
        """Get list of selected layers."""
        return [layer for layer, cb in self.layer_checks.items() if cb.GetValue()]

    def _fanout_power_nets(self):
        """#1318: ``{'power_nets', 'power_nets_widths'}`` from the route tab's
        fields for the fanout tab (qfn_fanout.py --power-nets /
        --power-nets-widths), both None when the fields are empty, unparsable
        or of different lengths -- the CLI refuses a mismatch, and a fanout
        that cannot read the widths lays every stub at its own width."""
        nets = _split_net_list(self.power_nets_ctrl.GetValue()) or None
        try:
            widths = [float(w) for w in self.power_widths_ctrl.GetValue().split()] or None
        except ValueError:
            widths = None
        if not nets or not widths or len(nets) != len(widths):
            return {'power_nets': None, 'power_nets_widths': None}
        return {'power_nets': nets, 'power_nets_widths': widths}

    def _selected_layer_costs(self):
        """Layer costs from the shared Basic-tab control, aligned to the
        SELECTED layers (what batch_route/generate_bga_fanout expect).

        The control's documented order is the board's full copper stack (its
        tooltip names it, and AI plans emit costs "in board layer order") --
        but the engines want one value per selected
        layer. With a subset of layers checked on a >N-layer board, the raw
        list crashed the fanout ("--layer-costs needs one value per layer").
        Translate by name: board-ordered input is subset to the checked
        layers; input already matching the selected count passes through.
        Anything else is returned raw so the engine's clear error stands.
        Empty/invalid -> [].
        """
        from .gui_utils import layer_costs_for_layers
        selected = self._get_selected_layers()
        return layer_costs_for_layers(self._typed_layer_costs(), selected,
                                      selected,
                                      self.pcb_data.board_info.copper_layers)

    def _typed_layer_costs(self):
        """The Basic-tab Layer Costs control's values as typed (floats, in the
        control's own order); [] when empty or not numbers."""
        lc_text = self.layer_costs_ctrl.GetValue().strip()
        try:
            return [float(c) for c in lc_text.split()] if lc_text else []
        except ValueError:
            return []

    def _validate_routing_inputs(self):
        """Validate routing inputs before starting.

        Returns:
            tuple: (selected_nets, selected_layers) if valid, (None, None) if invalid
        """
        # The finishing step looks at every net: the list hides the connected
        # ones, and a finished board has no other.
        selected_nets = ([n.name for n in self.pcb_data.nets.values() if n.name]
                         if self.rails_only.GetValue()
                         else self._get_selected_nets())
        if not selected_nets:
            wx.MessageBox(
                "Please select at least one net to route.",
                "No Nets Selected",
                wx.OK | wx.ICON_WARNING
            )
            return None, None

        selected_layers = self._get_selected_layers()
        if not selected_layers:
            wx.MessageBox(
                "Please select at least one layer.",
                "No Layers Selected",
                wx.OK | wx.ICON_WARNING
            )
            return None, None

        # #1146: refuse a malformed keep-away rule before routing starts
        # (route.py refuses it at argparse time). #1253: and one the board's
        # design brief declares, which the engine adds to this field's.
        try:
            from keep_away import parse_keep_away_rules, read_brief_keep_away
            parse_keep_away_rules(self.keep_away.GetValue())
            read_brief_keep_away(self.board_filename)
        except ValueError as e:
            wx.MessageBox(str(e), "Invalid Keep-away Rule",
                          wx.OK | wx.ICON_WARNING)
            return None, None
        try:
            from net_ordering import parse_net_priorities
            parse_net_priorities(self.net_priority.GetValue())
        except ValueError as e:
            wx.MessageBox(str(e), "Invalid Net Priority",
                          wx.OK | wx.ICON_WARNING)
            return None, None

        # A Net Clearances File route.py would fail to read is refused before
        # routing starts, not routed at the net classes instead.
        err = net_clearances_file_error(self.net_clearances_path.GetValue())
        if err:
            wx.MessageBox(err, "Invalid Net Clearances File",
                          wx.OK | wx.ICON_WARNING)
            return None, None

        return selected_nets, selected_layers

    @staticmethod
    def _safe_float(text, default):
        """Parse a float from a text control, falling back to default."""
        try:
            return float(str(text).strip())
        except (ValueError, TypeError):
            return default

    def _build_routing_config(self, selected_nets, selected_layers):
        """Build the routing configuration dictionary from UI controls.

        Args:
            selected_nets: List of selected net names
            selected_layers: List of selected layer names

        Returns:
            dict: Configuration for the router
        """
        config = {
            'nets': selected_nets,
            'layers': selected_layers,
            # Basic parameters
            'track_width': self._effective_track_width(),
            'clearance': self._effective_clearance(),
            # #581: via-in-pad policy (Basic tab; -1 = allowed)
            'same_net_pad_clearance': self._same_net_pad_clearance_value(),
            # #1842: a laser-drilled micro via span is not pinned to the fab floor
            'via_size': self._effective_via_size(laser=self._via_span_laser()),
            'via_from_class': not (self.via_size_check.GetValue()
                                    or self.via_drill_check.GetValue()),
            'via_drill': self._effective_via_drill(laser=self._via_span_laser()),
            'grid_step': self.grid_step.GetValue(),
            'via_cost': self.via_cost.GetValue(),
            'move_copper_text': self.move_text_check.GetValue(),
            'debug_lines': self.debug_lines_check.GetValue(),
            # Impedance routing
            'impedance': self.impedance_value.GetValue() if self.impedance_check.GetValue() else None,
            'impedance_declare_only': self.impedance_declare_only.GetValue(),
            'coplanar_gap': self.coplanar_gap.GetValue(),
            'coplanar_nets': _split_net_list(self.coplanar_nets_ctrl.GetValue()) or None,
            # Advanced parameters
            'max_iterations': self.max_iterations.GetValue(),
            'max_probe_iterations': self.max_probe_iterations.GetValue(),
            'heuristic_weight': self.heuristic_weight.GetValue(),
            'proximity_heuristic_factor': self.proximity_heuristic_factor.GetValue(),
            'turn_cost': self.turn_cost.GetValue(),
            'direction_preference_cost': self.direction_preference_cost.GetValue(),
            'max_ripup': self.max_ripup.GetValue(),
            'ripup_abandon_metric': self.ripup_abandon_metric.GetString(
                self.ripup_abandon_metric.GetSelection()),
            'ripup_blocker_select': self.ripup_blocker_select.GetString(
                self.ripup_blocker_select.GetSelection()),
            'ordering_strategy': self.ordering_strategy.GetString(self.ordering_strategy.GetSelection()),
            'fab_tier': self.fab_tier.GetString(self.fab_tier.GetSelection()),
            'fab_overrides_path': self.fab_overrides_path.GetValue().strip(),
            # --net-clearances FILE (Advanced tab); the route and diff workers
            # replace their class-derived map with it (explicit_net_clearances).
            'net_clearances_path': self.net_clearances_path.GetValue().strip(),
            'escalation': self._escalation_policy(),
            'board_floors': self._board_floor_dict(),
            'board_thickness': self._board_thickness(),  # #502
            # #1914: derived from the board (no control): the
            # copper-to-hole clearance the descent ladder prefers a
            # via's ring to hold (fab_tiers.set_via_hole_clearance).
            'hole_clearance': self._board_hole_clearance(),
            # #1262: what KiCad grades a Default net at when the DRC
            # settings writeback is off (fix_drc_settings False).
            'default_class_clearance': self._default_class_clearance(),
            'stub_proximity_radius': self.stub_proximity_radius.GetValue(),
            'stub_proximity_cost': self.stub_proximity_cost.GetValue(),
            'power_tap_neckdown': self.power_tap_neckdown_check.GetValue(),
            'neckdown_length': self.neckdown_length.GetValue(),
            'neckdown_taper_length': self.neckdown_taper_length.GetValue(),
            'via_proximity_cost': self.via_proximity_cost.GetValue(),
            'track_proximity_distance': self.track_proximity_distance.GetValue(),
            'track_proximity_cost': self.track_proximity_cost.GetValue(),
            'keep_away': self.keep_away.GetValue().strip(),
            'net_priority': self.net_priority.GetValue().strip(),
            'keep_away_free': self.keep_away_free.GetValue(),
            'keep_away_cost': self.keep_away_cost.GetValue(),
            'bga_proximity_radius': self.bga_proximity_radius.GetValue(),
            'bga_proximity_cost': self.bga_proximity_cost.GetValue(),
            'vertical_attraction_radius': self.vertical_attraction_radius.GetValue(),
            'vertical_attraction_cost': self.vertical_attraction_cost.GetValue(),
            'ripped_route_avoidance_radius': self.ripped_route_avoidance_radius.GetValue(),
            'ripped_route_avoidance_cost': self.ripped_route_avoidance_cost.GetValue(),
            'crossing_penalty': self.crossing_penalty.GetValue(),
            'routing_clearance_margin': self.routing_clearance_margin.GetValue(),
            'hole_to_hole_clearance': self._effective_hole_to_hole_clearance(),
            'board_edge_clearance': self._effective_board_edge_clearance(),
            'enable_layer_switch': self.enable_layer_switch.GetValue(),
            # Direction
            'direction': ['forward', 'backward'][self.direction_choice.GetSelection() - 1] if self.direction_choice.GetSelection() > 0 else None,
            # Options
            'add_teardrops': self.add_teardrops_check.GetValue(),
            'fix_drc_settings': self.fix_drc_check.GetValue(),
            'relax_drc_severities': self.relax_drc_severities_check.GetValue(),
            'clamp_netclasses': self._ceiling_on(),
            # #1492: the ceiling (#768), which the writeback clamps each
            # non-Default class to -- min(class, ceiling) -- None unchecked
            'clearance_ceiling': self._class_ceiling(),
            # Guide corridor (issue #7)
            'guide_corridor_enabled': self.guide_corridor_check.GetValue(),
            'guide_corridor_layer': self.guide_corridor_layer_ctrl.GetValue().strip() or defaults.GUIDE_CORRIDOR_LAYER,
            'guide_corridor_spacing': self._safe_float(self.guide_corridor_spacing_ctrl.GetValue(), defaults.GUIDE_CORRIDOR_SPACING),
            # Keepout zone (issue #27)
            'keepout_enabled': self.keepout_check.GetValue(),
            'mask_keepouts': self.mask_keepouts.GetValue(),
            'keepout_layer': self.keepout_layer_ctrl.GetValue().strip() or defaults.KEEPOUT_LAYER,
            # Clear User-layer graphics after a successful route (plugin-only)
            'clear_guide_layer': self.clear_guide_layer_check.GetValue(),
            'clear_keepout_layer': self.clear_keepout_layer_check.GetValue(),
            'verbose': self.verbose_check.GetValue(),
            'skip_routing': self.skip_routing_check.GetValue(),
            'debug_memory': self.debug_memory_check.GetValue(),
            'stats': self.stats_check.GetValue(),
            # MPS options
            'mps_reverse_rounds': self.mps_reverse_rounds.GetValue(),
            'mps_layer_swap': self.mps_layer_swap.GetValue(),
            'keep_input_copper': self.keep_input_copper.GetValue(),
            'defer_audits': self.defer_audits.GetValue(),
            'rails_only': self.rails_only.GetValue(),
            'class_track_widths': self.class_track_widths.GetValue(),
            'smoothing': self.smoothing.GetValue(),
            'force_reroute': self.force_reroute.GetValue(),
            'mps_segment_intersection': self.mps_segment_intersection.GetValue(),
            # Crossing/swap options
            'no_crossing_layer_check': self.no_crossing_layer_check.GetValue(),
            'can_swap_to_top_layer': self.can_swap_to_top.GetValue(),
            # Swappable nets
            'swappable_nets': self._get_swappable_nets() or None,
            'schematic_dir': self.schematic_dir_ctrl.GetValue() if self.update_schematic_check.GetValue() else None,
            # Length matching
            'length_match_groups': self._parse_length_match_groups(),
            'length_match_tolerance': self.length_match_tolerance.GetValue(),
            # #1503: the override over a .kicad_dru P/N skew rule, else None
            'intra_pair_tolerance': (self.length_match_tolerance.GetValue()
                                     if self.length_match_tolerance_check.GetValue()
                                     else None),
            'meander_amplitude': self.meander_amplitude.GetValue(),
            'meander_spacing': self.meander_spacing.GetValue(),
            # Time matching
            'time_matching': self.time_matching_check.GetValue(),
            'time_match_tolerance': self.time_match_tolerance.GetValue(),
        }

        # Parse power nets and widths
        power_nets_text = self.power_nets_ctrl.GetValue().strip()
        power_widths_text = self.power_widths_ctrl.GetValue().strip()
        if power_nets_text:
            config['power_nets'] = _split_net_list(power_nets_text)
            if power_widths_text:
                try:
                    config['power_nets_widths'] = [float(w) for w in power_widths_text.split()]
                except ValueError:
                    config['power_nets_widths'] = []
            else:
                config['power_nets_widths'] = []
        else:
            config['power_nets'] = []
            config['power_nets_widths'] = []

        # Parse no BGA zones
        no_bga_text = self.no_bga_zones_ctrl.GetValue().strip()
        if no_bga_text.upper() == 'ALL':
            config['no_bga_zones'] = []  # Empty list means disable all
        elif no_bga_text:
            config['no_bga_zones'] = _split_net_list(no_bga_text)
        else:
            config['no_bga_zones'] = None  # None means use BGA zones

        # #1842: the via span, as route.py's --via-span / --via-span-type
        _span_names = self.via_span.GetValue().replace(',', ' ').split()
        config['via_span'] = _span_names or None
        _span_type = self.via_span_type.GetStringSelection()
        config['via_span_type'] = _span_type if _span_type in ('micro', 'blind', 'buried') else None
        _span_escape = self.via_span_escape.GetStringSelection()
        config['via_span_escape'] = _span_escape if _span_escape in ('route', 'only') else None

        # Parse rip-pre-existing-nets (issue #103): empty -> None (keep
        # pre-existing tracks fixed), ALL -> ["*"], else fnmatch patterns.
        rip_existing_text = self.rip_existing_nets_ctrl.GetValue().strip()
        if not rip_existing_text:
            config['rip_existing_nets'] = None
        elif rip_existing_text.upper() == 'ALL':
            config['rip_existing_nets'] = ['*']
        else:
            config['rip_existing_nets'] = _split_net_list(rip_existing_text)

        # Parse layer costs
        config['layer_costs'] = self._selected_layer_costs()

        # RAW net patterns, CLI parity with route.py's net_name_patterns=
        # all_patterns. The engine uses them ONLY as #521 protection-override
        # patterns, and falls back to the expanded net_names when this is None
        # -- which is right for an INTERACTIVE selection (checking a net IS
        # naming it exactly) but WRONG for a plan step, whose '*'-globs the
        # plan executor expands to literal names before selecting them: the
        # fallback would then read every glob-matched protected net as
        # exactly-named and rip it, the exact hole #521 closed on the CLI.
        # Set by ai_plan.apply_step_selection per step; None = interactive.
        config['net_name_patterns'] = getattr(self, '_plan_net_globs', None)

        return config

    def _on_tabbed_view_changed(self, notebook):
        """Called when net panel's tabbed view is created or destroyed.

        Args:
            notebook: The wx.Notebook if tabbed view was created, None if destroyed
        """
        if notebook is None and hasattr(self, '_last_notebook') and self._last_notebook:
            # Tabbed view was destroyed - unbind from old notebook
            try:
                self._last_notebook.Unbind(wx.EVT_NOTEBOOK_PAGE_CHANGED)
            except Exception:
                pass  # Notebook may already be destroyed

        # Keep track of the notebook for cleanup
        self._last_notebook = notebook

    def _get_netclass_params(self, class_name):
        """Get parameters for a net class (from the project's .kicad_pro)."""
        return _get_netclass_parameters(class_name, self.pcb_data)

    def _group_nets_by_class(self, net_names):
        """Group net names by their net class.

        Args:
            net_names: List of net names

        Returns:
            dict: {class_name: [net_names]} mapping
        """
        # Use the net_to_class mapping from the net panel if available
        if (hasattr(self.net_panel, '_net_to_class') and
            self.net_panel._net_to_class):
            net_to_class = self.net_panel._net_to_class
        else:
            # Build mapping from pcb_data (sourced from .kicad_pro)
            from .fanout_gui import _get_net_classes_from_board
            net_to_class, _ = _get_net_classes_from_board(self.pcb_data)

        # Group nets by class
        groups = {}
        for net_name in net_names:
            class_name = net_to_class.get(net_name, 'Default')
            if class_name not in groups:
                groups[class_name] = []
            groups[class_name].append(net_name)

        return groups

    def _maybe_offer_planes_for_power_nets(self, selected_nets):
        """If GND and/or VCC is selected without an existing zone, ask the user
        whether they want to create a plane first.

        Returns True if the user accepted and was navigated to the Planes tab
        (so the caller should abort routing); False otherwise.
        """
        # During an automated AI plan run the plan sequences its own
        # route_planes steps - don't interrupt or abort the route step.
        if getattr(self, '_suppress_plane_offer', False):
            return False
        # Suggested net -> layer mappings to offer.
        suggestions = [('GND', 'B.Cu'), ('VCC', 'F.Cu')]

        # The selected net each suggestion names, as it appears in the PCB: the
        # net of that name, else the root sheet's (net_queries.named_net: 'GND'
        # is GND, and never also a sheet's separate /Expansion/GND), else the one
        # selected net that spells it in another case.
        from net_queries import named_net

        def selected_net(want):
            one = named_net(want, set(selected_nets))
            if one is not None:
                return one
            alike = [n for n in selected_nets if n and n.lstrip('/').upper() == want.upper()]
            return alike[0] if len(alike) == 1 else None

        # Existing zones in the loaded PCB - skip suggesting these.
        existing_zone_keys = set()
        from kicad_parser import pour_zones
        # POURS only: a teardrop (#1164) is not "this net already pours here".
        for z in pour_zones(getattr(self.pcb_data, 'zones', None)):
            existing_zone_keys.add((z.net_name, z.layer))

        to_offer = []  # list of (actual_net_name, layer)
        for want, layer in suggestions:
            actual = selected_net(want)
            if actual is None:
                continue
            if (actual, layer) in existing_zone_keys:
                continue
            if (actual, layer) in self._plane_prompt_dismissed:
                continue
            to_offer.append((actual, layer))

        if not to_offer:
            return False

        # Build the dialog message.
        bullets = "\n".join(f"  • {net} → {layer}" for net, layer in to_offer)
        msg = (
            "Before routing, would you like to create power/ground plane(s) "
            "for the selected net(s)?\n\n"
            f"{bullets}\n\n"
            "Choosing Yes opens the Planes tab with the assignment(s) pre-filled. "
            "You can then click 'Create Planes' there before coming back to route."
        )
        answer = wx.MessageBox(
            msg,
            "Create plane first?",
            wx.YES_NO | wx.ICON_QUESTION,
            parent=self,
        )
        if answer != wx.YES:
            # Remember the dismissal so we don't pester them again this session.
            for entry in to_offer:
                self._plane_prompt_dismissed.add(entry)
            return False

        # Switch to Planes tab, ensure Create mode, and append the assignments.
        planes_idx = None
        for i in range(self.notebook.GetPageCount()):
            if self.notebook.GetPageText(i) == "Planes":
                planes_idx = i
                break
        if planes_idx is None:
            wx.MessageBox(
                "Couldn't find the Planes tab.", "Error",
                wx.OK | wx.ICON_ERROR, parent=self,
            )
            return False

        existing = self.planes_tab.assignment_panel.get_assignments()
        existing_keys = {(tuple(nets), tuple(layers)) for nets, layers in existing}
        for net, layer in to_offer:
            key = ((net,), (layer,))
            if key not in existing_keys:
                existing.append(([net], [layer]))
        self.planes_tab.assignment_panel.set_assignments(existing)

        self.notebook.SetSelection(planes_idx)
        return True

    def _on_route(self, event):
        """Handle route button click."""
        # Pick up any board changes since the last sync BEFORE routing -- most
        # importantly footprint/pad moves from a preceding optimize_caps step,
        # so the router sees the caps where they ACTUALLY are, not where they
        # were at load (#362). Segments/vias/zones/footprints all refresh here.
        self._sync_pcb_data_from_board()
        selected_nets, selected_layers = self._validate_routing_inputs()
        if selected_nets is None:
            return

        # If the user selected GND and/or VCC and there's no zone for them yet,
        # offer to create planes first. If they accept, jump to the Planes tab
        # with the assignment(s) pre-added and don't start routing.
        if (not self.rails_only.GetValue()
                and self._maybe_offer_planes_for_power_nets(selected_nets)):
            return

        # Disable UI during routing
        self.route_btn.Disable()
        self.cancel_btn.SetLabel("Cancel")
        self._cancel_requested = False
        self._routing_start_time = time.time()

        # Build configuration
        config = self._build_routing_config(selected_nets, selected_layers)

        # Run routing in a thread. _apply_pending stays True until the
        # results have actually been APPLIED to the board on the main
        # thread: the worker queues the apply via wx.CallAfter, so the
        # thread can be dead while the copper is still in the event queue
        # -- re-enabling the button on thread death alone let the plan
        # executor start the NEXT step before this one's tracks landed
        # (Andy's 'tracks don't all appear, rerun fixes it').
        self._apply_pending = True
        self._reports = WorkerReports(self)
        self.status_text.SetLabel(f"Routing {len(selected_nets)} net(s)...")
        self.progress_bar.SetValue(0)
        # (no App Nap while it runs: app_nap; ended in _poll_routing)
        from . import app_nap
        app_nap.hold(self, 'KiCad Routing Tools: routing')
        self._routing_thread = threading.Thread(
            target=self._run_routing,
            args=(config,),
            daemon=True
        )
        self._routing_thread.start()

        # Poll for completion
        self._poll_routing()

    def _run_routing(self, config):
        """Run the routing in a background thread."""
        # Start a fresh clearance ledger so a prior operation's fine-pitch
        # clearance doesn't leak into this board's DRC floor.
        import clearance_ledger
        clearance_ledger.reset()
        from fab_tiers import set_fab_tier_from_config
        set_fab_tier_from_config(config)
        # Set up stdout redirection to capture routing output
        original_stdout = sys.stdout
        sys.stdout = StdoutRedirector(self._append_log, original_stdout)

        try:
            try:
                # Capture stdout during import so startup_checks messages
                # are preserved for error reporting
                import io
                captured = io.StringIO()
                old_stdout = sys.stdout
                sys.stdout = captured
                try:
                    from route import batch_route
                finally:
                    sys.stdout = old_stdout
                    captured_output = captured.getvalue()
                if captured_output:
                    self._append_log(captured_output)
            except _STARTUP_FAILURES as e:
                # StartupCheckError as well as SystemExit (#457 item 3): the
                # checks now raise instead of exiting when route.py is IMPORTED,
                # which is exactly what this call site does. Catching only
                # SystemExit here would turn the friendly dependency dialog below
                # into a raw traceback in the plugin.
                captured_output = captured.getvalue() if 'captured' in dir() else ''
                # Which dependencies are missing -- or present and TOO OLD,
                # which is the same failure wearing a different face and used
                # to be invisible here: this block probed with `except
                # ImportError` alone, so a numpy from before 1.22 reported
                # nothing and the user was left with scipy's numpy-version
                # warning and `'numpy._DTypeMeta' object is not subscriptable`.
                #
                # It CALLS the shared probe rather than restating it. The list
                # was hand-mirrored from startup_checks for exactly as long as
                # it took to drift. Pillow stays out of it because
                # ROUTING_PACKAGES leaves it out (#887): routing draws nothing,
                # so blocking the routing dialog on it would refuse a board
                # this GUI can route. The raster gate lives in
                # startup_checks.check_render_dependencies, at the render sites.
                from startup_checks import (ROUTING_PACKAGES,
                                            dependency_problems,
                                            format_problems)
                problems = dependency_problems(ROUTING_PACKAGES)
                if problems:
                    raise RuntimeError(format_problems(
                        problems,
                        "Python dependencies missing or too old:"))

                # Check if Rust router is the problem
                try:
                    rust_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'rust_router')
                    if rust_dir not in sys.path:
                        sys.path.insert(0, rust_dir)
                    if ROOT_DIR not in sys.path:
                        sys.path.insert(0, ROOT_DIR)
                    import rust_alloc  # noqa: F401  # issue #419: MIMALLOC_PURGE_DELAY before grid_router
                    import grid_router
                except ImportError:
                    msg = "Rust router module not found.\n\n"
                    msg += "Build it by running:\n"
                    msg += "  python3 build_router.py\n\n"
                    msg += "from the KiCadRoutingTools directory."
                    raise RuntimeError(msg)

                # Include any captured output in the error message
                if captured_output.strip():
                    raise RuntimeError(captured_output.strip())
                raise RuntimeError(f"Startup check failed: {e}")

            # Build net_clearances for ALL nets on the PCB
            # This ensures obstacles from nets with larger clearance (e.g., Wide class pads)
            # are properly expanded even when routing nets from a different class
            net_clearances = {}
            net_name_to_id = {net.name: net.net_id for net in self.pcb_data.nets.values()}
            try:
                from .fanout_gui import _get_net_classes_from_board
                all_net_to_class, all_class_names = _get_net_classes_from_board(self.pcb_data)
                # Cache class clearances
                class_clearance_cache = {}
                for cname in all_class_names:
                    params = self._get_netclass_params(cname)
                    if params:
                        class_clearance_cache[cname] = params.get('clearance', config['clearance'])
                    else:
                        class_clearance_cache[cname] = config['clearance']
                # Build net_clearances for every NON-Default net (#530 decision 2,
                # mirroring list_nets.net_clearance_map_by_id): the run's clearance
                # IS the Default class this run, so a Default-only net takes the
                # base and gets no entry -- an entry at the class's STORED value
                # would route it at that instead of the requested one.
                for net_name, net_id in net_name_to_id.items():
                    cname = all_net_to_class.get(net_name, 'Default')
                    if cname == 'Default':
                        continue
                    net_clearances[net_id] = class_clearance_cache.get(cname, config['clearance'])
                # #530: the Clearance ceiling box (== the CLI passing --clearance-ceiling)
                # caps each class at min(class, ceiling) -- the ceiling, which
                # may sit above the run's clearance (#1698). Unchecked = every
                # other class routed at its own clearance, no clamp.
                if config.get('clamp_netclasses', False):
                    from fab_tiers import cap_net_clearances  # #1561 discloses
                    net_clearances = cap_net_clearances(
                        net_clearances, config['clearance_ceiling'],
                        net_names={n.net_id: n.name for n in self.pcb_data.nets.values()},
                        class_of=all_net_to_class)
            except Exception as e:
                print(f"Warning: Could not get net class clearances: {e}")
                # Fall back to using config clearance for all nets
            # route.py --net-clearances FILE: the explicit map replaces the
            # class-derived one above, used as given (route.py main).
            _explicit = explicit_net_clearances(config.get('net_clearances_path'),
                                                self.pcb_data)
            if _explicit is not None:
                net_clearances = _explicit

            # Re-read user-layer guide polylines live from the board (over IPC)
            # using the configured layer, so a path drawn this session is used
            # without saving the file first (issue #7).
            if config.get('guide_corridor_enabled'):
                guide_layer = config.get('guide_corridor_layer', 'User.1')
                try:
                    from kicad_ipc_adapter import get_board, read_guide_paths
                    board = get_board()
                    if board is not None:
                        self.pcb_data.guide_paths = read_guide_paths(board, guide_layer)
                        print(f"Guide corridor: found {len(self.pcb_data.guide_paths)} "
                              f"polyline(s) on {guide_layer}")
                        if not self.pcb_data.guide_paths:
                            print(f"  (No graphic lines found on {guide_layer} - "
                                  f"draw a line there to guide routing.)")
                except Exception as e:
                    print(f"Warning: could not read guide paths from board: {e}")

            # Re-read user-layer keepout polygons live from the board (over IPC)
            # using the configured layer (issue #27).
            if config.get('keepout_enabled'):
                keepout_layer = config.get('keepout_layer', 'User.2')
                try:
                    from kicad_ipc_adapter import get_board, read_keepout_zones
                    board = get_board()
                    if board is not None:
                        self.pcb_data.keepout_zones = read_keepout_zones(board, keepout_layer)
                        print(f"Keepout: found {len(self.pcb_data.keepout_zones)} "
                              f"polygon(s) on {keepout_layer}")
                        if not self.pcb_data.keepout_zones:
                            print(f"  (No closed polygon found on {keepout_layer} - "
                                  f"draw a polygon there to keep tracks out.)")
                except Exception as e:
                    print(f"Warning: could not read keepout zones from board: {e}")

            def _stage_live_board():
                """Temp-save the LIVE board for the finalize's oracle leg.

                Returns a path the engine owns and deletes, or None so the
                engine falls back to the post-apply oracle. Never raises: the
                oracle leg is an earner, never a blocker.
                """
                try:
                    import tempfile
                    from kicad_ipc_adapter import save_board_snapshot
                    with tempfile.NamedTemporaryFile(
                            suffix='.kicad_pcb', delete=False) as _f:
                        _p = _f.name
                    # The oracle leg needs the copper, not a .kicad_pro.
                    # save_board_snapshot is SaveCopyOfDocument with
                    # include_project=False -- the IPC equivalent of the SWIG
                    # path's aSkipSettings=True, and for the same reason: the
                    # implicit project-settings save merges the pre-migration
                    # on-disk project JSON with KiCad's migrated in-memory
                    # view and throws on any key whose type changed. It also
                    # leaves the user's own open file untouched.
                    #
                    # (No save_board_via_ui_thread here, #688: that marshals a
                    # wx-backed C++ SaveBoard off the routing worker thread,
                    # which deadlocked the SWIG plugin on Windows. kipy is a
                    # socket client in our OWN process -- no wx call, no
                    # deadlock to dodge.)
                    save_board_snapshot(_p)
                    # #627: the snapshot deliberately carries no project, so
                    # the oracle's exact-fill refill would fall back to
                    # pcbnew's STOCK rules -- the "bare board refills at stock
                    # rules" trap -- and price its A* off a different fill than
                    # the CLI computes on the same copper.
                    #
                    # The SWIG front rebuilds a .kicad_pro from the live board's
                    # in-memory design settings (stage_live_project_rules),
                    # because that is where its update_live_drc_floors clamps
                    # live. Under IPC there is nothing in memory to read and
                    # nothing that needs reading: kipy cannot write live design
                    # settings, so this session's floors were written to the
                    # REAL sibling .kicad_pro on disk (apply_drc_settings_fix).
                    # Copying the siblings therefore stages the current rules,
                    # not a reconstruction of them -- and brings the .kicad_dru
                    # along, whose per-layer clearances (#498) the refill also
                    # honours and which the SWIG path does not carry at all.
                    try:
                        import shutil
                        from copy_board import SIBLING_EXTS
                        from kicad_ipc_adapter import get_board_full_path
                        _live = get_board_full_path()
                        if _live and _live.endswith('.kicad_pcb'):
                            _sb = _live[: -len('.kicad_pcb')]
                            _db = _p[: -len('.kicad_pcb')]
                            for _ext in SIBLING_EXTS:
                                if os.path.isfile(_sb + _ext):
                                    shutil.copy2(_sb + _ext, _db + _ext)
                    except Exception as _e627:
                        print(f"(could not stage the board's project rules "
                              f"for the plane-finalize oracle: {_e627})")
                    return _p
                except Exception as e:
                    print(f"(could not stage the live board for the "
                          f"plane-finalize oracle: {e})")
                    return None

            def run_batch(net_names, track_width, clearance, via_size, via_drill):
                """Run batch_route with given parameters."""
                return batch_route(
                    input_file=self.board_filename,
                    output_file="",  # Not used when return_results=True
                    net_names=net_names,
                    # #581: the Basic tab's via-in-pad policy (explicit value;
                    # the dialog control is the session authority).
                    same_net_pad_clearance=self._same_net_pad_clearance_value(),
                    layers=config['layers'],
                    track_width=track_width,
                    # #435 companion: Track Width override UNCHECKED -> the width was
                    # not explicitly set, matching the CLI's omitted --track-width.
                    # Without impedance the engine routes each net at its OWN netclass
                    # width; with impedance it floors solved widths at the fab tier
                    # instead of the default width (#610 -- the engine guards the
                    # netclass path itself, so no impedance term here anymore).
                    track_width_from_class=not self.track_width_check.GetValue(),
                    # #530 decision 4: unchecked Via Size/Drill == the CLI
                    # omitting --via-size/--via-drill -> per-net class vias.
                    via_from_class=not (self.via_size_check.GetValue()
                                        or self.via_drill_check.GetValue()),
                    clearance=clearance,
                    via_size=via_size,
                    via_drill=via_drill,
                    grid_step=config['grid_step'],
                    via_cost=config['via_cost'],
                    impedance=config.get('impedance'),
                    impedance_declare_only=config.get('impedance_declare_only', False),
                    coplanar_gap=config.get('coplanar_gap', 0.0),
                    coplanar_nets=config.get('coplanar_nets'),
                    max_iterations=config['max_iterations'],
                    max_probe_iterations=config.get('max_probe_iterations', 5000),
                    heuristic_weight=config['heuristic_weight'],
                    proximity_heuristic_factor=config.get(
                        'proximity_heuristic_factor',
                        defaults.PROXIMITY_HEURISTIC_FACTOR),
                    turn_cost=config['turn_cost'],
                    direction_preference_cost=config.get('direction_preference_cost', defaults.DIRECTION_PREFERENCE_COST),
                    max_rip_up_count=config['max_ripup'],
                    ripup_abandon_metric=config.get('ripup_abandon_metric', defaults.RIPUP_ABANDON_METRIC),
                    ripup_blocker_select=config.get('ripup_blocker_select', defaults.RIPUP_BLOCKER_SELECT),
                    ordering_strategy=config['ordering_strategy'],
                    direction_order=config.get('direction'),
                    stub_proximity_radius=config['stub_proximity_radius'],
                    stub_proximity_cost=config['stub_proximity_cost'],
                    power_tap_neckdown=config.get('power_tap_neckdown', True),
                    neckdown_length=config.get('neckdown_length', defaults.NECKDOWN_LENGTH),
                    neckdown_taper_length=config.get('neckdown_taper_length', defaults.NECKDOWN_TAPER_LENGTH),
                    via_proximity_cost=config['via_proximity_cost'],
                    track_proximity_distance=config['track_proximity_distance'],
                    track_proximity_cost=config['track_proximity_cost'],
                    keep_away=split_keep_away_specs(config.get('keep_away')) or None,
                    net_priority=config.get('net_priority') or None,
                    keep_away_free=config.get('keep_away_free', defaults.KEEP_AWAY_FREE),
                    keep_away_cost=config.get('keep_away_cost', defaults.KEEP_AWAY_COST),
                    bga_proximity_radius=config.get('bga_proximity_radius', 7.0),
                    bga_proximity_cost=config.get('bga_proximity_cost', 0.2),
                    vertical_attraction_radius=config.get('vertical_attraction_radius', 1.0),
                    vertical_attraction_cost=config.get('vertical_attraction_cost', 0.0),
                    ripped_route_avoidance_radius=config.get('ripped_route_avoidance_radius', 1.0),
                    ripped_route_avoidance_cost=config.get('ripped_route_avoidance_cost', 0.1),
                    crossing_penalty=config.get('crossing_penalty', 1000.0),
                    routing_clearance_margin=config['routing_clearance_margin'],
                    hole_to_hole_clearance=config['hole_to_hole_clearance'],
                    board_edge_clearance=config['board_edge_clearance'],
                    enable_layer_switch=config['enable_layer_switch'],
                    crossing_layer_check=not config.get('no_crossing_layer_check', False),
                    can_swap_to_top_layer=config.get('can_swap_to_top_layer', False),
                    swappable_net_patterns=config.get('swappable_nets'),
                    schematic_dir=config.get('schematic_dir'),
                    mps_reverse_rounds=config.get('mps_reverse_rounds', False),
                    mps_layer_swap=config.get('mps_layer_swap', False),
                    keep_input_copper=config.get('keep_input_copper', False),
                    defer_audits=config.get('defer_audits', False),
                    rails_only=config.get('rails_only', False),
                    class_track_widths=config.get('class_track_widths', False),
                    smoothing=config.get('smoothing', True),
                    mps_segment_intersection=config.get('mps_segment_intersection', False),
                    guide_corridor_enabled=config.get('guide_corridor_enabled', False),
                    guide_corridor_layer=config.get('guide_corridor_layer', 'User.1'),
                    guide_corridor_spacing=config.get('guide_corridor_spacing', 0.0),
                    keepout_enabled=config.get('keepout_enabled', False),
                    mask_keepouts=config.get('mask_keepouts', defaults.MASK_KEEPOUTS),
                    keepout_layer=config.get('keepout_layer', 'User.2'),
                    power_nets=config.get('power_nets', []),
                    power_nets_widths=config.get('power_nets_widths', []),
                    disable_bga_zones=config.get('no_bga_zones'),
                    via_span=config.get('via_span'),
                    via_span_type=config.get('via_span_type'),
                    via_span_escape=config.get('via_span_escape'),
                    rip_existing_nets=config.get('rip_existing_nets'),
                    force_reroute=config.get('force_reroute', False),
                    # RAW patterns (pre-expansion), like the CLI main: the #521
                    # protection override must see what was TYPED/PLANNED, not
                    # the expanded names. None (interactive) = the engine's
                    # net_names fallback, which is the same semantic there.
                    net_name_patterns=config.get('net_name_patterns'),
                    layer_costs=config.get('layer_costs', []),
                    length_match_groups=config.get('length_match_groups'),
                    length_match_tolerance=config.get('length_match_tolerance', 0.1),
                    meander_amplitude=config.get('meander_amplitude', 1.0),
                    meander_spacing=config.get('meander_spacing', defaults.MEANDER_SPACING),
                    time_matching=config.get('time_matching', False),
                    time_match_tolerance=config.get('time_match_tolerance', 1.0),
                    add_teardrops=config.get('add_teardrops', False),
                    verbose=config.get('verbose', False),
                    skip_routing=config.get('skip_routing', False),
                    debug_memory=config.get('debug_memory', False),
                    collect_stats=config.get('stats', False),
                    debug_lines=config['debug_lines'],
                    cancel_check=self._reports.cancelled,
                    progress_callback=self._reports.progress,
                    return_results=True,
                    pcb_data=self.pcb_data,
                    net_clearances=net_clearances,
                    # #1285: the Fix DRC settings box, as the CLI passes
                    # --no-fix-drc-settings. Inert here today (the in-run
                    # floor sync it gates writes FILES, and this run writes
                    # none), passed so the engine never assumes a writeback
                    # the user turned off.
                    fix_drc_settings=config.get('fix_drc_settings', True),
                    # #562 parity: let the plane finalize run its ORACLE leg
                    # IN-RUN, at the CLI's own sequence point, by handing it a
                    # save of the LIVE board to stage onto. Saving the live
                    # board (not re-reading self.board_filename) is the whole
                    # point -- the file on disk lacks copper that earlier
                    # chain steps applied in this session.
                    stage_board_fn=_stage_live_board,
                )

            # Standard routing with a single set of parameters for all selected nets
            successful, failed, total_time, results_data = run_batch(
                config['nets'],
                config['track_width'],
                config['clearance'],
                config['via_size'],
                config['via_drill'],
            )

            if self._cancel_requested:
                wx.CallAfter(self._routing_finished, self._routing_cancelled)
            else:
                # Calculate wall time from button press
                wall_time = time.time() - self._routing_start_time
                # Apply results to pcbnew on main thread
                wx.CallAfter(self._routing_finished,
                             self._apply_results_to_board, results_data,
                             successful, failed, wall_time, config)

        except RoutingCancelled:
            wx.CallAfter(self._routing_finished, self._routing_cancelled)
        except Exception as e:
            wx.CallAfter(self._routing_finished, self._routing_error, str(e))
        finally:
            # Restore original stdout
            sys.stdout = original_stdout

    def _routing_finished(self, handler, *args):
        """Main-thread completion wrapper: run the apply/cancel/error
        handler, then clear _apply_pending so _poll_routing may re-enable
        the button (the plan executor's busy signal). The run is over: it can
        no longer be cancelled, and the dialog not yet be closed."""
        self.cancel_btn.Disable()
        try:
            done = handler(*args)
            # The apply handler returned: this step's result is on the board,
            # unless it says KiCad did not take it (False). The cancel and
            # error handlers produce none (ai_plan stops there).
            if handler == self._apply_results_to_board and done is not False:
                from .gui_utils import mark_plan_step_produced
                mark_plan_step_produced(self)
        finally:
            self._apply_pending = False

    def _poll_routing(self):
        """Poll for routing thread completion AND results application."""
        if (self._routing_thread and self._routing_thread.is_alive()) \
                or getattr(self, '_apply_pending', False):
            if self._routing_thread and self._routing_thread.is_alive():
                self._reports.show()
            wx.CallLater(100, self._poll_routing)
        else:
            from . import app_nap
            app_nap.release(self)
            self.route_btn.Enable()
            self.cancel_btn.SetLabel("Close")
            self.cancel_btn.Enable()

    def _apply_status(self, message):
        """The APPLY phase runs on the UI thread: gui_utils.apply_status."""
        apply_status(self, message)

    def _apply_results_to_board(self, results_data, successful, failed,
                                total_time, config):
        """Apply routing results to the open board via the IPC adapter.

        Delegates under a log tee: the worker's stdout redirect is restored
        before this main-thread handler runs, so without it the apply/oracle/
        refill narration reached the terminal but never the log tab.
        """
        from .gui_utils import redirect_prints_to_log
        with redirect_prints_to_log(self._append_log):
            return self._apply_results_to_board_body(
                results_data, successful, failed, total_time, config)

    def _apply_results_to_board_body(self, results_data, successful, failed,
                                     total_time, config):
        """Apply routing results to the open board via the IPC adapter.

        The adapter also applies pad/stub net swaps (target swaps) and stub
        layer modifications BEFORE adding the new tracks - the routes were
        created assuming these swaps, so skipping them leaves shorts at
        swapped pads.
        """
        from kicad_ipc_adapter import (
            apply_routing_results,
            get_board,
            move_copper_text_to_silkscreen,
            move_copper_graphics_to_silkscreen,
        )

        board = get_board()
        if board is None:
            wx.MessageBox("Board is no longer open", "Error", wx.OK | wx.ICON_ERROR)
            return False

        from kicad_ipc_adapter import undo_steps
        undo_from = undo_steps()
        self._apply_status("Applying copper to the board...")

        # Move copper text to silkscreen if enabled (separate commit so it
        # appears as its own undo step). Pad/stub net swaps (target swaps) and
        # stub layer mods are applied inside apply_routing_results below via the
        # IPC adapter - no separate SWIG apply_swaps_to_board needed.
        text_moved = 0
        if config.get('move_copper_text', True):
            try:
                text_moved = move_copper_text_to_silkscreen(board)
            except Exception as e:
                print(f"Warning: failed to move copper text: {e}")
            # The CLI writer pairs text + graphic relocations, so move copper
            # logos/graphics too (issue #146) - else a net-less copper logo
            # shorts the routed copper in GUI output but not the CLI's. Via the
            # IPC adapter (kipy), not the SWIG pcbnew path.
            try:
                gfx_moved = move_copper_graphics_to_silkscreen(board)
                if gfx_moved:
                    print(f"Moved {gfx_moved} copper graphic(s)/logo(s) to silkscreen")
            except Exception as e:
                print(f"Warning: failed to move copper graphics: {e}")

        # Push tracks + vias (+ optional debug lines) as a single commit. The
        # adapter also strips the original-board dead-end copper the post-route
        # sweep flagged (issue #84, via results_data['segments_to_remove']).
        try:
            counts = apply_routing_results(
                board,
                results_data,
                pcb_data=self.pcb_data,
                add_debug_lines=bool(config.get('debug_lines', False)),
                message=f"KiCadRoutingTools: route {successful} nets",
            )
        except Exception as e:
            wx.MessageBox(
                f"Failed to apply routing results to KiCad:\n\n{e}",
                "Apply error", wx.OK | wx.ICON_ERROR,
            )
            return False
        tracks_added = counts["tracks"]
        vias_added = counts["vias"]
        debug_lines_added = counts["debug_lines"]
        tracks_removed = counts.get("removed", 0)
        # What KiCad refused of the new copper (create_items_checked): the
        # counts above are what it KEPT; the message below names the rest.
        from kicad_ipc_adapter import rejection_line
        refused_line = rejection_line(counts)

        # #666 scoped cap move -- the GUI twin of route.py moving the cap in
        # its written file. The bare-ball rescue shipped an escape via onto a
        # MOVABLE cap with a relocation verified at rescue time. The engine
        # mirrored the move into the model and re-welded the cap's nets IN-RUN
        # on a staged board (stage_board_fn) at the CLI's sequence point -- the
        # weld's copper is already in this change-set -- and posted the move
        # here, because only this applier holds the live board. A move the
        # engine could not re-weld (no staged board: reweld == 'applier') is
        # re-welded below, before the plane-finalize fallback oracle -- the
        # CLI's order (its re-weld precedes the finalize). No refill between:
        # nothing here reads the live fill, and the step ends with one.
        _cmv = results_data.get('pending_cap_moves') or None
        _cmv_applied = []
        if _cmv and _cmv.get('moves'):
            try:
                from kicad_ipc_adapter import apply_footprint_moves
                from net_rescue import mirror_cap_moves
                _mv666 = list(_cmv['moves'])
                self._apply_status("Moving the cap(s) off the rescue via(s)...")
                print(f"  #666 scoped cap move: relocating {len(_mv666)} "
                      f"cap(s) off rescue via(s): "
                      + ', '.join(m['reference'] for m in _mv666))
                apply_footprint_moves(
                    board, _mv666, pcb_data=self.pcb_data,
                    message="KiCadRoutingTools: #666 scoped cap move",
                    applied_out=_cmv_applied)
                if _cmv_applied:
                    # The CLI's own mirror, idempotent (absolute targets).
                    mirror_cap_moves(self.pcb_data, _cmv_applied)
            except Exception as e:
                print(f"  (scoped cap move failed: {e})")
        _cmv_nets = sorted({n for _m in _cmv_applied
                            if _m.get('reweld', 'applier') == 'applier'
                            for n in (_m.get('net_names') or [])})
        if _cmv_nets:
            # #666 re-weld, FALLBACK only (the engine had no staged board): the
            # CLI's oracle_reconnect on the moved cap's nets, as the staged-
            # save oracle on the live board with the engine's spec
            # (net_rescue.cap_move_reweld_spec, the one the CLI builds its call
            # from). Post-apply, so its copper misses the engine's #984
            # soft-joint bridge -- the reason the in-run weld is the normal path.
            try:
                import routing_defaults as defaults
                from routing_config import GridRouteConfig
                from kicad_ipc_adapter import apply_oracle_reconnect
                _okw666 = {}
                for _k in ('layers', 'layer_costs'):
                    if _cmv.get(_k):
                        _okw666[_k] = list(_cmv[_k])
                _edge666 = 0.0
                try:
                    from kicad_ipc_adapter import get_board_full_path
                    from fix_kicad_drc_settings import effective_board_edge_clearance
                    _pp666 = get_board_full_path()
                    if _pp666:
                        _edge666 = effective_board_edge_clearance(_pp666, 0.0)
                except Exception:
                    _edge666 = 0.0
                # #1290: the engine's resolved edge floor and #581 via
                # clearance, as on the plane-finalize fallback below.
                if (_cmv.get('board_edge_clearance') or 0) > 0:
                    _edge666 = _cmv['board_edge_clearance']
                if (_cmv.get('same_net_pad_clearance') or 0) > 0:
                    _okw666['same_net_pad_clearance'] = _cmv['same_net_pad_clearance']
                _cfg666 = GridRouteConfig(
                    clearance=_cmv.get('clearance') or defaults.CLEARANCE,
                    track_width=_cmv.get('track_width') or defaults.TRACK_WIDTH,
                    via_size=_cmv.get('via_size') or defaults.VIA_SIZE,
                    via_drill=_cmv.get('via_drill') or defaults.VIA_DRILL,
                    grid_step=_cmv.get('grid_step') or defaults.GRID_STEP,
                    board_edge_clearance=_edge666,
                    layer_clearances=dict(_cmv.get('layer_clearances') or {}),
                    **_okw666)
                self._apply_status("Re-welding the moved cap(s)...")
                _orc666 = apply_oracle_reconnect(
                    board, nets=_cmv_nets, config=_cfg666,
                    pcb_data=self.pcb_data,
                    track_via_clearance=(_cmv.get('track_via_clearance')
                                         or defaults.PLANE_TRACK_VIA_CLEARANCE),
                    hole_to_hole_clearance=(_cmv.get('hole_to_hole_clearance')
                                            or defaults.HOLE_TO_HOLE_CLEARANCE),
                    net_widths_by_name=_cmv.get('net_widths_by_name'),
                    net_clearances_by_name=_cmv.get('net_clearances_by_name'),
                    message="KiCadRoutingTools: #666 cap-move re-weld",
                    progress_callback=(
                        lambda c, t, m="": self._apply_status(
                            f"{m} ({c}/{t})" if t else m)))
                if not _orc666 or not _orc666.get('available', True):
                    print(f"  #666 cap-move re-weld: DID NOT RUN -- "
                          f"{(_orc666 or {}).get('why', 'no reason recorded')}"
                          f"; the re-weld is unchecked")
                else:
                    print(f"  #666 cap-move re-weld: "
                          f"{_orc666.get('links_routed', 0)} link(s) welded, "
                          f"{_orc666.get('remaining', -1)} remaining")
            except Exception as e:
                print(f"(#666 cap-move re-weld skipped: {e})")

        # Clear guide/keepout User-layer graphics after a successful route, if
        # requested (only for features that were actually enabled this run).
        if successful > 0:
            cleared = 0
            try:
                from kicad_ipc_adapter import clear_user_layer_graphics
                if config.get('clear_guide_layer') and config.get('guide_corridor_enabled'):
                    cleared += clear_user_layer_graphics(
                        board, config.get('guide_corridor_layer', 'User.1'))
                if config.get('clear_keepout_layer') and config.get('keepout_enabled'):
                    cleared += clear_user_layer_graphics(
                        board, config.get('keepout_layer', 'User.2'))
            except Exception as e:
                print(f"Warning: could not clear guide/keepout layer(s): {e}")
            if cleared:
                print(f"Cleared {cleared} graphic(s) from the guide/keepout User layer(s)")

        # Plane-finalize ORACLE leg (#562) -- FALLBACK PATH ONLY.
        # Normally the finalize runs the oracle IN-RUN (stage_board_fn above),
        # at the CLI's own sequence point, so its copper lands before the
        # final reconciliation and its unroutable links feed custody. The
        # engine posts 'plane_finalize_oracle' only when it could NOT stage a
        # board (no callback, or the save failed); then the copper is already
        # on the live board and the staged-save oracle runs here instead (the
        # planes-tab pattern). Post-apply means the reconcile has already run,
        # so this path earns completion but cannot feed custody.
        _pfo = results_data.get('plane_finalize_oracle') or None
        if _pfo and _pfo.get('nets'):
            try:
                import routing_defaults as defaults
                from routing_config import GridRouteConfig
                from kicad_ipc_adapter import apply_oracle_reconnect
                # #338 parity: the adapter's snapshot has no sibling
                # .kicad_pro, so resolve the copper-to-edge rule from the
                # LIVE board's real project and pass it in the config.
                _edge_mm = 0.0
                try:
                    from kicad_ipc_adapter import get_board_full_path
                    from fix_kicad_drc_settings import effective_board_edge_clearance
                    _pcb_path = get_board_full_path()
                    if _pcb_path:
                        _edge_mm = effective_board_edge_clearance(_pcb_path, 0.0)
                except Exception:
                    _edge_mm = 0.0
                # #658: the engine posts layers / layer_costs (and, by name, the
                # power-net widths) BECAUSE the CLI finalize prices layers for
                # its oracle leg.
                # Left out, the weld router runs at UNIFORM layer economics --
                # welds cross a priced-up plane layer for free and the #658
                # forbidden-layer guards go inert. The SWIG front passes them
                # as run_kicad_oracle_on_live_board kwargs; this front builds
                # the config itself, so they have to be set here.
                #
                # #1033/#1133/#1137: the per-net widths and the resolved class
                # map are NOT put on this config. The engine posts them by net
                # NAME (net_widths_by_name / net_clearances_by_name), because
                # the snapshot the oracle parses numbers its nets afresh and an
                # id-keyed map would land on other nets; the oracle re-keys
                # them onto each parse, as on the SWIG front.
                #
                # Added only when the engine actually sent a value: these are
                # dataclass FACTORY fields, so an explicit None is not the
                # same as leaving them out -- `layers=None` would replace the
                # ['F.Cu','B.Cu'] default with None rather than fall back to it.
                _okw = {}
                for _k in ('layers', 'layer_costs'):
                    if _pfo.get(_k):
                        _okw[_k] = list(_pfo[_k])
                # #1290: the engine run's resolved copper-to-edge floor and
                # #581 via clearance, which the CLI's oracle config carries;
                # the SWIG front passes them as run_kicad_oracle_on_live_board
                # kwargs. Not > 0 = the live board's edge rule, and vias may
                # land in same-net pads, as before.
                if (_pfo.get('board_edge_clearance') or 0) > 0:
                    _edge_mm = _pfo['board_edge_clearance']
                if (_pfo.get('same_net_pad_clearance') or 0) > 0:
                    _okw['same_net_pad_clearance'] = _pfo['same_net_pad_clearance']
                _ocfg = GridRouteConfig(
                    clearance=_pfo.get('clearance') or defaults.CLEARANCE,
                    track_width=_pfo.get('track_width') or defaults.TRACK_WIDTH,
                    via_size=_pfo.get('via_size') or defaults.VIA_SIZE,
                    via_drill=_pfo.get('via_drill') or defaults.VIA_DRILL,
                    grid_step=_pfo.get('grid_step') or defaults.GRID_STEP,
                    board_edge_clearance=_edge_mm,
                    # #498: the adapter's temp save has no .kicad_dru sibling
                    layer_clearances=dict(_pfo.get('layer_clearances') or {}),
                    **_okw)
                # Runs on the UI thread like the rest of apply, so it reports
                # through _apply_status (which forces the repaint) rather than
                # the engine-thread callback.
                _orc = apply_oracle_reconnect(
                    board, nets=_pfo['nets'], config=_ocfg,
                    pcb_data=self.pcb_data,
                    track_via_clearance=defaults.PLANE_TRACK_VIA_CLEARANCE,
                    hole_to_hole_clearance=_pfo.get('hole_to_hole_clearance')
                    or defaults.HOLE_TO_HOLE_CLEARANCE,
                    net_widths_by_name=_pfo.get('net_widths_by_name'),
                    net_clearances_by_name=_pfo.get(
                        'net_clearances_by_name'),
                    progress_callback=(
                        lambda c, t, m="": self._apply_status(
                            f"{m} ({c}/{t})" if t else m)))
                if _orc.get('links_routed'):
                    print(f"Plane-finalize oracle: routed "
                          f"{_orc['links_routed']} missing link(s)")
                elif _orc.get('available') is False:
                    # #713: an oracle that COULD NOT RUN used to be
                    # byte-identical here to one that ran and found everything
                    # connected -- both an empty result, both silent. A clean
                    # verdict that nothing actually checked is UNBACKED, and
                    # saying so is the point: the operator can then tell a
                    # verified board from an unchecked one.
                    _why713 = (_orc.get('why') or _orc.get('reason')
                               or 'no reason given')
                    print(f"Plane-finalize oracle: UNBACKED -- no missing "
                          f"links were reported, but the oracle could not run "
                          f"({_why713}), so this is not evidence that the "
                          f"planes are connected")
            except Exception as e:
                print(f"(plane-finalize oracle skipped: {e})")

        # Make the open project's DRC floors consistent with the routed values
        # (issue #160), the IPC counterpart of route.py's fix_kicad_drc_settings
        # auto-fix. Edits the .kicad_pro on disk (kipy can't write live design
        # settings) and prompts the user to reload. Best-effort.
        if successful > 0:
            from .gui_utils import apply_drc_settings_fix, held_hole_clearance_live
            import clearance_ledger
            _eff = (clearance_ledger.effective(config.get('clearance'))
                    if config.get('clearance') else config.get('clearance'))
            if config.get('fix_drc_settings', True):
                # #1842: the micro vias' own rule, as fix_project_for_output
                # writes it -- before the floors, against the rules before them
                from .gui_utils import live_micro_via_rule
                live_micro_via_rule(self.pcb_data, None, results_data, _eff)
            # #1493: the copper-to-hole floor this step HELD, lowered only to
            # what the copper it drew needs -- route.py's step_hole_clearance,
            # as the differential tab writes it (#1369)
            apply_drc_settings_fix(
                config, hole_clearance=held_hole_clearance_live(
                    self.pcb_data, None, results_data, _eff))

        # #521: persist this run's tool records (protected nets, impedance,
        # #1503's matched skews, #1379's power widths, #678's pour-served
        # balls), engine-noted during batch_route -- at this step boundary
        # whether or not anything routed or the floors were written (#1415),
        # or the notes linger until some later consumer writes them.
        # The finishing step (rails_only) routed nothing, so it states no
        # via-to-pad clearance; the widths it was given are recorded.
        from .gui_utils import persist_live_tool_records
        persist_live_tool_records(None, None if config.get('rails_only')
                                  else config.get('same_net_pad_clearance'))

        # The pours around the new copper (#362), once, after the last commit:
        # KiCad itself refills nothing on one.
        from kicad_ipc_adapter import refill_pours
        self._apply_status("Refilling zones around the new copper...")
        refill_pours(board)

        # Sync pcb_data so subsequent routing and connectivity checks see
        # the new tracks. BuildConnectivity / Refresh are NOT needed under
        # IPC: KiCad does both on each commit.
        self._apply_status("Syncing board data...")
        self._sync_pcb_data_from_board()

        # Update UI and show completion message
        done = f"Complete: {successful} routed, {failed} failed"

        _rails = results_data.get('rail_widths') if config.get('rails_only') else None
        if _rails is not None:
            done = f"Complete: {_rails['mm']:.1f} mm of power track widened"
            msg = (f"Power tracks widened: {_rails['mm']:.1f} mm on {len(_rails['nets'])} net(s)\n"
                   f"Under the width asked for: {_rails['under_mm_before']:.1f} -> "
                   f"{_rails['under_mm']:.1f} mm\n")
        else:
            msg = f"Routing complete!\n\n"
            msg += f"Successfully routed: {successful} nets\n"
            msg += f"Failed: {failed}\n"
        msg += f"Time: {total_time:.1f}s\n\n"
        msg += f"Added to board:\n"
        msg += f"  {tracks_added} segments\n"
        msg += f"  {vias_added} vias\n"
        if refused_line:
            msg += f"  {refused_line}\n"
        if tracks_removed > 0:
            msg += f"  {tracks_removed} dead-end stub(s) removed\n"
        if text_moved > 0:
            msg += f"  {text_moved} text items moved to silkscreen\n"
        if debug_lines_added > 0:
            msg += f"  {debug_lines_added} debug lines\n"
        # If any nets failed, append heuristic suggestions for what to tweak.
        if failed > 0:
            try:
                from routing_diagnostics import (
                    suggest_route_adjustments, format_suggestions_for_dialog)
                suggestions = suggest_route_adjustments(
                    failed=failed, total=successful + failed, config=config)
                block = format_suggestions_for_dialog(suggestions)
                if block:
                    msg += "\n" + block + "\n"
            except Exception as e:
                print(f"Warning: failed to build routing suggestions: {e}")
        from kicad_ipc_adapter import undo_hint
        msg += f"\nUse {undo_hint(undo_from)} to revert changes."

        self.status_text.SetLabel(done)
        if getattr(getattr(self, 'GetTopLevelParent', lambda: self)(), '_suppress_completion_popups', False):
            print(msg)  # unattended plan run: no per-step OK dialog
        else:
            wx.MessageBox(msg, "Routing Complete", wx.OK | wx.ICON_INFORMATION)

        # Clear the selected nets since they've been routed
        self.net_panel._checked_nets.clear()
        # Also uncheck all visible checkboxes
        for i in range(self.net_panel.net_list.GetCount()):
            self.net_panel.net_list.Check(i, False)
        # Uncheck in tabbed view if active
        if self.net_panel._tabbed_net_lists:
            for check_list in self.net_panel._tabbed_net_lists.values():
                for i in range(check_list.GetCount()):
                    check_list.Check(i, False)

        # Check connectivity after dialog is dismissed
        self._check_connectivity_with_progress(bar=False)

        # Refresh net list to hide newly connected nets (don't sync from visible since we just cleared)
        self.net_panel.refresh(sync_from_visible=False)
        self._update_status_bar()
        self.status_text.SetLabel(done)
        self.progress_bar.SetValue(100)

        # The finishing step routed nothing: no landing to pull back (and no
        # floor to state, above, as route.py --rails-only carries the project
        # through).
        if config.get('rails_only'):
            return

        # Castellated landings (run-6 fix 1.7, IPC twin of route.py's
        # retract_castellated_landings): track ends that landed inside a
        # castellated pad's edge-clearance zone are pulled back to the pad's
        # inner reach. The effective edge rule is the larger of the config
        # value and the board's own copper-to-edge constraint -- read from the
        # real project file, since kipy exposes no design-settings getter for
        # m_CopperEdgeClearance.
        try:
            from kicad_ipc_adapter import (apply_castellated_landing_retract,
                                           get_board_full_path)
            _cfg_edge = config.get('board_edge_clearance') or 0.0
            _live_edge = 0.0
            try:
                from fix_kicad_drc_settings import effective_board_edge_clearance
                _pcb_path = get_board_full_path()
                if _pcb_path:
                    _live_edge = effective_board_edge_clearance(_pcb_path, 0.0)
            except Exception:
                _live_edge = 0.0
            apply_castellated_landing_retract(
                board, board_edge_clearance=max(_cfg_edge, _live_edge))
        except Exception as e:
            print(f"  (skipped castellated-landing retract: {e})")

        # No per-step update_live_drc_floors under IPC: kipy cannot write live
        # design settings, so apply_drc_settings_fix (above) already wrote the
        # routed floors to the sibling .kicad_pro instead.

    def _routing_cancelled(self):
        """Handle routing cancellation."""
        discard_run(self._sync_pcb_data_from_board)
        self.progress_bar.SetValue(0)
        self.status_text.SetLabel("Cancelled")

    def _routing_error(self, error_msg):
        """Handle routing error."""
        discard_run(self._sync_pcb_data_from_board)
        self.progress_bar.SetValue(0)
        self.status_text.SetLabel("Error")
        wx.MessageBox(
            f"Routing error:\n\n{error_msg}",
            "Routing Error",
            wx.OK | wx.ICON_ERROR
        )

    def get_settings(self):
        """Get all current dialog settings for persistence."""
        return get_dialog_settings(self)
