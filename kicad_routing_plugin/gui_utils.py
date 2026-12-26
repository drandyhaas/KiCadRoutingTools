"""
KiCad Routing Tools - GUI Utilities

Shared utilities for the plugin GUI.
"""

import time

# Re-entrancy latch for ui_thread_status (see below). Module-level, not
# per-tab: a nested repaint can reach a DIFFERENT tab's helper.
_IN_UI_STATUS = False

# Secondary sink for ui_thread_status messages. The AI-tab plan executor
# registers one while a plan runs: its own status mirror is POLL-driven
# (wx.CallLater), so a step that runs ON the UI thread (fanout, cap
# optimize, every tab's apply phase) blocks the poll and the AI tab froze
# even while the working tab's label was repainting. ui_thread_status
# pushes each message here as well, so the tab the user is actually
# LOOKING at moves too. fn(message); None = no mirror.
_UI_STATUS_MIRROR = None


def set_ui_status_mirror(fn):
    """Register (or clear, with None) the secondary ui_thread_status sink."""
    global _UI_STATUS_MIRROR
    _UI_STATUS_MIRROR = fn


#: Set True on a plan step's owner (the routing dialog, or the tab that runs
#: the step) when its operation PRODUCED ITS RESULT -- applied to the live
#: board, an empty result included. It is the GUI's "the step's output board
#: exists": a CLI step that refuses, fails or is interrupted writes no output,
#: so the next step of the chain fails on the missing file and the chain stops
#: there. The plan executor clears it before each step and stops the plan when
#: the step ends without it, so a refusal path nobody marks still stops.
PLAN_STEP_PRODUCED = '_plan_step_produced'


def mark_plan_step_produced(owner):
    """Record that `owner`'s operation produced its result (see above)."""
    setattr(owner, PLAN_STEP_PRODUCED, True)


# Timestamp of the last UI-category event-loop pump (see ui_thread_status):
# throttles the YieldFor so a fast message burst stays cheap.
_LAST_UI_YIELD = 0.0


def save_board_via_ui_thread(path, board, timeout_s=None):
    """Plugin-side alias for :func:`ui_thread.save_board_on_ui_thread` (#688).

    The implementation is ENGINE-side because the engine makes worker-thread
    pcbnew calls of its own (the live-fill provider in
    ``kicad_parser.build_pcb_data_from_board``), so the guard cannot live only
    here. See that module for the py-spy evidence and the reasoning.
    """
    return save_board_via_ui_thread_ex(path, board, timeout_s)[0]


def save_board_via_ui_thread_ex(path, board, timeout_s=None):
    """Plugin-side alias for :func:`ui_thread.save_board_on_ui_thread_ex`
    (#828): ``(ok, SaveStatus)``, so a caller can tell the 120 s expiry
    (this machine, this moment -- retryable) from a ``SaveBoard`` exception
    (this board -- it will throw again) instead of one bare ``False``."""
    from ui_thread import save_board_on_ui_thread_ex, SAVE_BOARD_UI_TIMEOUT_S
    return save_board_on_ui_thread_ex(
        path, board,
        SAVE_BOARD_UI_TIMEOUT_S if timeout_s is None else timeout_s)


def progress_view(current, total, label):
    """(percent 0..100 or None, text) of an engine progress report
    ``progress_callback(current, total, label)``, the one way every tab shows
    one: a counted report is ``label (current/total)`` at current/total; a
    FRACTION report (``progress_stages.WHOLE``: a step of many stages, the QFN
    lattice's) is its label as it says it -- it carries its own counts -- at
    its fraction; an uncounted one (total 0) is its label with no percent.
    wx-free."""
    label = str(label or '')
    if not total:
        return None, label
    pct = max(0, min(100, int(100 * current / total)))
    try:
        from progress_stages import is_fraction
        if is_fraction(total):
            return pct, label
    except Exception:                                       # noqa: BLE001
        pass
    return pct, f"{label} ({current}/{total})"


#: A worker's status line unchanged this long (seconds) shows how long it has
#: been unchanged (tick_stage_clock).
STAGE_CLOCK_AFTER = 2.0


def tick_stage_clock(owner, status_text):
    """A running worker's status line, from the tab's poll: where it has said
    the same thing for STAGE_CLOCK_AFTER seconds or more -- one search, a zone
    refill, a board read, work no engine counts -- the seconds it has, after
    it ('... - 12 s'), so the line shows the run alive and how long this stage
    has run. The engine's next report replaces it. State on OWNER (the tab).
    Guarded: it never breaks the poll."""
    try:
        cur = status_text.GetLabel()
        now = time.monotonic()
        st = getattr(owner, '_stage_clock', None)
        if st is None or cur != st[2]:
            owner._stage_clock = [cur, now, cur]
            return
        n = int(now - st[1])
        if n >= STAGE_CLOCK_AFTER:
            text = f"{st[0]} - {n} s"
            if text != st[2]:
                status_text.SetLabel(text)
                st[2] = text
    except Exception:                                       # noqa: BLE001
        pass


#: A tab's status text from its Cancel to the end of its run.
CANCELLING = "Cancelling..."
#: The part of a step's bar its engine fills; the rest is the apply's.
ENGINE_SHARE = 0.95


class WorkerReports:
    """What the engine on a tab's WORKER THREAD says to the window: kept here,
    the newest report alone, until the tab's own poll shows it (`show`).

    Keeping it is all the engine pays, however often it reports: no wx call and
    no sleep. A wx.CallAfter a report (and one a printed line) filled the
    window's queue, which wx empties before it paints or takes a click, each
    entry waiting for the interpreter the engine holds: a chatty engine froze
    the window it reported to. `progress` and `cancelled` are the engine's
    progress_callback and cancel_check; a report of a run that was cancelled
    ends it (RoutingCancelled).

    A compiled search holds the interpreter for all its seconds, and every wx
    call of the window's poll waits for one to end: where they follow one
    another, the poll takes as many of them as it has calls. So an engine that
    has not seen the window come by for a while (`cancelled`, which it asks
    between them) stands aside a hundredth of a second for it."""

    def __init__(self, tab):
        self.tab = tab
        self.said = self.shown = None
        self.looked = time.monotonic()

    def progress(self, current, total, label=''):
        if self.cancelled():
            from routing_exceptions import RoutingCancelled
            raise RoutingCancelled
        self.heard(current, total, label)

    def heard(self, current, total, label=''):
        """A report a child printed, read on the window's own thread: kept,
        and never the end of a cancelled run (a child's end is its Stop)."""
        self.said = current, total, label

    def cancelled(self):
        now = time.monotonic()
        if now - self.looked > 0.3:
            self.looked = now
            time.sleep(0.01)
        return self.tab._cancel_requested

    def show(self):
        """The newest report on the tab's status line and bar, or the seconds
        the last one has stood (tick_stage_clock); once Cancel was pressed,
        CANCELLING and nothing else until the run has ended."""
        self.looked = time.monotonic()
        tab, said = self.tab, self.said
        if tab._cancel_requested:
            if tab.status_text.GetLabel() != CANCELLING:
                tab.status_text.SetLabel(CANCELLING)
        elif said is self.shown:
            tick_stage_clock(tab, tab.status_text)
        else:
            self.shown = said
            pct, text = progress_view(*said)
            if pct is not None:
                if tab.progress_bar.GetRange() != 100:
                    tab.progress_bar.SetRange(100)
                tab.progress_bar.SetValue(int(ENGINE_SHARE * pct))
            tab.status_text.SetLabel(text)


def fill_list(lst, rows):
    """ROWS [(its cells' texts, its colour or None)] shown by the wx.ListCtrl
    LST: only what has changed is set, so a list a run refreshes several times
    a second neither flickers nor jumps back to its top while someone reads."""
    lst.Freeze()
    try:
        while lst.GetItemCount() > len(rows):
            lst.DeleteItem(lst.GetItemCount() - 1)
        for i, (cells, colour) in enumerate(rows):
            if i == lst.GetItemCount():
                lst.InsertItem(i, cells[0])
            for c, text in enumerate(cells):
                if lst.GetItemText(i, c) != text:
                    lst.SetItem(i, c, text)
            colour = colour or lst.GetForegroundColour()
            if lst.GetItemTextColour(i) != colour:
                lst.SetItemTextColour(i, colour)
    finally:
        lst.Thaw()


def engine_beside_window(tab, engine, *args, **kw):
    """ENGINE(*args, progress_callback=.., **kw) on a worker thread, for a step
    a handler of the window runs itself (the cap pass): the window goes on
    meanwhile, shows how far it is and takes a Cancel. Returns what it
    returned, raises what it raised."""
    import threading
    import wx
    reports, box = WorkerReports(tab), {}

    def work():
        try:
            box['got'] = engine(*args, progress_callback=reports.progress, **kw)
        except BaseException as e:                          # noqa: BLE001
            box['raised'] = e
    worker = threading.Thread(target=work, daemon=True)
    worker.start()
    while worker.is_alive():
        worker.join(0.05)
        reports.show()
        if _UI_STATUS_MIRROR is not None:
            _UI_STATUS_MIRROR(tab.status_text.GetLabel())
        wx.YieldIfNeeded()
    if 'raised' in box:
        raise box['raised']
    return box['got']


def apply_status(tab, message):
    """A step's work on the WINDOW'S thread -- its result applied to the board
    -- says what it is at (ui_thread_status), the tab's bar a part of what is
    left further on."""
    status_text, bar = getattr(tab, 'status_text', None), getattr(tab, 'progress_bar', None)
    at = None
    try:
        at = 100.0 * bar.GetValue() / (bar.GetRange() or 1)
        at += (100.0 - at) / 4
    except Exception:                                       # noqa: BLE001
        pass
    ui_thread_status(status_text, bar, message, percent=at)


def discard_run(sync_pcb_data=None):
    """A run that was cancelled, or failed, thrown away: nothing of it reaches
    the board, and nothing of it may stay behind. The engine worked on the
    dialog's own model of the board, which SYNC_PCB_DATA reads back from the
    board -- the Planes and Fanout tabs start from that model as it stands, and
    met copper no board has. And the records it noted for this step's apply
    (persist_live_tool_records) are dropped, or the next step's apply writes
    them onto a board without the copper they speak of."""
    import deferred_audits
    import improvement_gate
    import protected_nets as pn
    for consume in (pn.consume_protection_candidates, pn.consume_impedance_specs,
                    pn.consume_intra_pair_tolerances, pn.consume_power_widths,
                    pn.consume_pour_served_pads, pn.consume_qfn_lattice_parts,
                    improvement_gate.consume_lap_history, deferred_audits.consume):
        consume()
    if sync_pcb_data is not None:
        sync_pcb_data()


def ui_thread_status(status_text, progress_bar, message, percent=None):
    """Show `message` for work running ON the wx main thread.

    Engine-thread progress reaches the UI through wx.CallAfter, so the main
    loop paints it. Work that runs ON the main thread (the apply phase, the
    fanout, the plane-copper cleanup) BLOCKS that loop, so a bare SetLabel
    would not repaint until the work finished -- the previous phase's label
    stays on screen and reads as a hang.

    Repainting from inside a KiCad ACTION PLUGIN is the delicate part, and the
    reason this is one guarded helper rather than three hand-rolled copies:

      * Only ever touch wx from the main thread. Off-thread callers are
        marshalled with CallAfter instead (never dropped).
      * Refresh + Update ONLY the static text. `wx.Gauge.Pulse()` starts an
        indeterminate ANIMATION -- on macOS that schedules timers and can
        dispatch events re-entrantly, which is exactly what corrupts the
        thread state PYTHON_ACTION_PLUGIN::CallMethod releases on return
        (a PyGILState_Release fatal abort takes KiCad down with it).
      * A latch, because Update() runs the paint path and a nested call from
        it must not recurse.
      * Fully guarded: a status update must never break the work it reports.

    macOS caveat that shaped this function: wxWindow.Update() CANNOT force a
    synchronous repaint on wxOSX/Cocoa -- painting only happens when the run
    loop turns (the wx docs call this out; Andy's report confirms it: labels
    set + Refresh + Update during a blocking fanout never appeared on screen).
    So after invalidating the label(s), this pumps the event loop for the
    UI/paint CATEGORY ONLY, throttled: wx.EventLoopBase.YieldFor(
    wx.EVT_CATEGORY_UI) dispatches paint/geometry events and RE-QUEUES
    everything else -- user input (a stray click, the dialog's close button)
    and timers (the plan executor's poll) are NOT dispatched, so nothing can
    re-enter a handler mid-run. This is deliberately narrower than the plain
    wx.Yield() the tabs use once at run start.

    PERCENT (0..100), where given, puts `progress_bar` at that value -- a
    determinate SetValue, which starts no animation (the bar of a worker's
    run: the fanout tab's engines report through here, marshalled).

    Escape hatch: KICAD_NO_UI_STATUS_REPAINT=1 sets the label but never forces
    the paint or pumps the loop. The status then lags on blocking phases (the
    pre-fix behaviour), which is strictly cosmetic -- so if a repaint from
    inside the plugin ever destabilises a KiCad build, the label is the thing
    to give up, not the run.
    """
    global _IN_UI_STATUS, _LAST_UI_YIELD
    if _IN_UI_STATUS:
        return
    try:
        import os
        import time
        import wx
        if not wx.IsMainThread():
            wx.CallAfter(ui_thread_status, status_text, progress_bar, message,
                         percent)
            return
        _IN_UI_STATUS = True
        try:
            no_repaint = os.environ.get('KICAD_NO_UI_STATUS_REPAINT', '') in \
                ('1', 'yes', 'true')
            if percent is not None and progress_bar:
                try:
                    if progress_bar.GetRange() != 100:
                        progress_bar.SetRange(100)
                    progress_bar.SetValue(max(0, min(100, int(percent))))
                except Exception:                           # noqa: BLE001
                    pass
            if status_text:
                status_text.SetLabel(message)
                if not no_repaint:
                    status_text.Refresh()
                    status_text.Update()
            if _UI_STATUS_MIRROR is not None:
                # Push to the AI tab's mirror (inside the latch, so a
                # paint-triggered nested call cannot recurse). Guarded
                # separately: a dead mirror widget must not break the
                # working tab's own status.
                try:
                    _UI_STATUS_MIRROR(message)
                except Exception:
                    pass
            if not no_repaint:
                # Actually PAINT the invalidated labels (see macOS caveat in
                # the docstring). Throttled so a fast per-ball burst costs a
                # bounded number of loop turns; a slow phase paints every
                # message. Guarded: a failed pump degrades to the lagging
                # label, never breaks the run.
                now = time.monotonic()
                if now - _LAST_UI_YIELD >= 0.05:
                    _LAST_UI_YIELD = now
                    try:
                        loop = wx.EventLoopBase.GetActive()
                        # IsRunning guard: only pump a loop that is actually
                        # dispatching (KiCad's MainLoop). An activated-but-
                        # never-run loop (synthetic harnesses) asserts inside
                        # YieldFor's pending-event sweep.
                        if loop is not None and loop.IsRunning():
                            loop.YieldFor(wx.EVT_CATEGORY_UI)
                    except Exception:
                        pass
        finally:
            _IN_UI_STATUS = False
    except Exception:
        _IN_UI_STATUS = False


def layer_costs_for_layers(costs, layers, selected_layers, copper_layers):
    """The Basic tab's Layer Costs values as one cost per entry of `layers`.

    The control is read the way it is written: one value per SELECTED routing
    layer, else one per board copper layer (its tooltip's order and an AI
    plan's order). Either way the values are placed on `layers` BY
    NAME -- the engines price them positionally, and a plane step routes on
    F.Cu + its pour layers + B.Cu, not on the selected layers. Returns [] when
    the control is empty. A count that matches neither list is returned as
    typed: the engine reads it positionally against `layers`, and refuses it
    when it is not one value per layer (routing_config.layer_costs_count_error).
    Raises ValueError, naming the layers, when the values are for the selected
    layers and `layers` holds one that is not selected (found reviewing #1269:
    the Planes tab handed create_plane the selected layers' costs against its
    own layer list, so a 4-layer board's default costs priced the wrong
    layers and left the unrequested inner layer routable)."""
    costs = list(costs or [])
    if not costs:
        return []
    by_name = None
    for names in (selected_layers, copper_layers):
        if names and len(costs) == len(names):
            by_name = dict(zip(names, costs))
            break
    if by_name is None:
        return costs
    missing = [l for l in layers if l not in by_name]
    if missing:
        raise ValueError(
            f"Layer Costs gives {len(costs)} value(s), one per selected layer "
            f"({' '.join(selected_layers)}), but this step also routes on "
            f"{' '.join(missing)}: give one value per copper layer "
            f"({' '.join(copper_layers)}) instead")
    return [by_name[l] for l in layers]


import threading
from contextlib import contextmanager


@contextmanager
def redirect_prints_to_log(append_log):
    """Route print() output into the GUI log for the duration of a block,
    while preserving the original stdout (StdoutRedirector tees, not swallows).

    One shared helper because the audit found the coverage was accidental:
    the route/diff/planes WORKERS redirected, but the fanout tab never did,
    and every tab's APPLY phase runs after its worker restored stdout -- so
    engine narration (fanout escapes, the oracle reconnect, zone refills,
    plane cleanup) reached the terminal but never the log tab. Guarded:
    append_log=None (or a failure) degrades to plain stdout, never breaks
    the work.
    """
    import sys
    if not append_log:
        yield
        return
    original = sys.stdout
    try:
        sys.stdout = StdoutRedirector(append_log, original)
    except Exception:
        yield
        return
    try:
        yield
    finally:
        sys.stdout = original


#: What was said before a tab's log capture began, for the next capture to carry.
_log_notes = []


def note_for_the_log(text):
    """Say `text` in the log of the run it concerns. A run's parameters are read
    before its tab starts capturing stdout, so a plain print there reaches the
    terminal and never the log a GUI user reads: held until the next capture
    starts, or printed now inside one."""
    import sys
    if isinstance(sys.stdout, StdoutRedirector):
        print(text)
    else:
        _log_notes.append(text)


def apply_drc_settings_fix(cfg, *, diff_pair=False, fix_kwargs=None,
                           hole_clearance=None):
    """Loosen the open project's DRC floors to the routed values (issue #160).

    The IPC counterpart of the CLI route auto-fix. Shared by every routing tab
    so the config-key mapping and the user-facing reload note live in one place.
    Reads the floors from `cfg` (the tab's routing config dict) and delegates to
    the IPC adapter, which edits the sibling `.kicad_pro` on disk and gives the
    open KiCad the same rules (set_live_rules). One older than 11 does not take
    them: then the user must RELOAD the project, and that is printed.

    No-op (returns None) when cfg disables it (`fix_drc_settings` False) or the
    board has no project file on disk yet. Best-effort and fully guarded -- a
    failure here must never block applying the routes.

    `diff_pair=True` also lowers the Default net class's differential-pair
    geometry to the routed gap/width (the diff tab's track_width is the per-pair
    trace width).

    `fix_kwargs` replaces the floors read off `cfg` with keywords decided
    elsewhere -- the fanout tab's, from fix_kicad_drc_settings.
    fanout_fix_kwargs, the ONE decision bga_fanout's / qfn_fanout's mains and
    both GUI fronts read. The gate stays `cfg`'s, so every tab's writeback
    still goes through this one choke point (#693). The Planes tab's come
    from fix_kicad_drc_settings.plane_fix_kwargs (#1319), as route_planes'
    main writes them.

    `hole_clearance` (cfg-built floors only) is the copper-to-hole floor the
    step HELD (`held_hole_clearance_live`, #1369/#1493); a `fix_kwargs`
    caller puts it in its own dict.

    The step's tool records are persisted whatever the gate says
    (`persist_live_tool_records`, #1415): they are not DRC floors.
    """
    _snpc_rec = (cfg or {}).get('same_net_pad_clearance')
    if not (cfg and cfg.get('fix_drc_settings', True)):
        persist_live_tool_records(None, _snpc_rec)
        return None
    try:
        from kicad_ipc_adapter import (get_board, live_project_file, read_rules,
                                       set_live_rules, write_drc_settings_to_project)
        board = get_board()
        if board is None:
            return None
        before = read_rules(live_project_file())
        import clearance_ledger
        _clr = cfg.get('clearance')
        kwargs = dict(fix_kwargs) if fix_kwargs is not None else dict(
            # Graded at the smallest clearance any step actually routed at,
            # as route.py / route_diff.py write it and the SWIG tabs do.
            clearance=clearance_ledger.effective(_clr) if _clr else _clr,
            hole_to_hole=cfg.get('hole_to_hole_clearance'),
            edge_clearance=cfg.get('board_edge_clearance'),
            track_width=cfg.get('track_width'),
            via_diameter=cfg.get('via_size'),
            via_drill=cfg.get('via_drill'),
            keep_thermal=cfg.get('keep_thermal', False),
            # #439/#768 writeback half. The Min-Clearance override IS the
            # GUI's "--clearance was GIVEN": ticked -> each net routed at
            # min(its class, the ceiling), so the classes must be clamped down
            # to match or KiCad grades correct copper against the wider stock
            # class. Unticked -> every net routed at its OWN class and the
            # classes are PRESERVED.
            #
            # Gated rather than left to fix_project_for_output's own True
            # default, which clamped on both branches: the tabs read
            # `clamp_netclasses` when they PRICE (routing_dialog's net_clearances
            # cap, fanout's netclass_ceiling), so the writeback must read the
            # same key or the two halves decide differently -- #782 in the
            # other direction. Every tab's config carries it (signal, diff,
            # planes and fanout all set it off self.clearance_check); the
            # False default matches "the operator never ticked the override".
            clamp_nondefault_netclasses=bool(cfg.get('clamp_netclasses', False)),
            # #1492: the raw ceiling the clamped classes land at, None when
            # the box is unticked
            class_ceiling=cfg.get('clearance_ceiling'),
            hole_clearance=hole_clearance,
        )
        if diff_pair and fix_kwargs is None:
            kwargs['diff_pair_gap'] = cfg.get('diff_pair_gap')
            kwargs['diff_pair_width'] = cfg.get('track_width')
        proj = write_drc_settings_to_project(board, **kwargs)
        if proj:
            left = set_live_rules(proj, before, board)
            print(f"DRC settings: loosened Board Setup floors in {proj}"
                  + ("" if left else " and in the open KiCad"))
            if left:
                print(f"  NOTE: {left}.")
        # The tool records, after the floors, as the CLI writes them (#521,
        # #581, #678, #1379, #1503), and whatever the write did (#1415).
        persist_live_tool_records(None, _snpc_rec)
        return proj
    except Exception as e:
        print(f"(skipped DRC-settings write-back: {e})")
        persist_live_tool_records(None, _snpc_rec)
        return None


def persist_live_tool_records(board=None, same_net_pad_clearance=None):
    """Record the step's tool records -- protected nets, impedance
    declarations, the P/N skews matched (#1503), the power widths asked for
    (#1379), pour-served balls (#678), the audits a route step deferred
    (--defer-audits) and an active same-net pad via clearance (#581) -- the
    IPC twin of main's helper of the same name, and
    INDEPENDENT of the DRC-floor writeback: "Fix DRC settings after routing"
    unchecked keeps the floors where they are, it must not void the step's
    records (#1415).

    Into the open board's project file, through protected_nets
    (tool_records), and from there into the open KiCad
    (kicad_ipc_adapter.keep_live_records), whose own save would drop them.
    `board` is unused (main's tabs pass theirs): the path comes from the
    adapter. Each consume empties its queue, so calling this twice records
    nothing twice. Best-effort: never raises."""
    try:
        from protected_nets import (consume_protection_candidates,
                                    consume_impedance_specs,
                                    consume_pour_served_pads,
                                    consume_intra_pair_tolerances,
                                    consume_power_widths,
                                    persist_protected_nets,
                                    persist_impedance_specs,
                                    persist_pour_served_pads,
                                    persist_intra_pair_tolerances,
                                    persist_power_widths,
                                    persist_same_net_pad_clearance,
                                    pro_path_for_board)
        from kicad_ipc_adapter import get_board_full_path
        _bf = get_board_full_path()
        if not _bf:
            return
        _pro = pro_path_for_board(_bf)
        persist_protected_nets(_pro, consume_protection_candidates())
        persist_impedance_specs(_pro, consume_impedance_specs())
        persist_intra_pair_tolerances(_pro, consume_intra_pair_tolerances())
        persist_power_widths(_pro, consume_power_widths())
        persist_pour_served_pads(_pro, consume_pour_served_pads())
        # the parts qfn_fanout's lattice method laid (a later fanout step
        # lays them no more), same step boundary
        from protected_nets import (consume_qfn_lattice_parts,
                                    persist_qfn_lattice_parts)
        persist_qfn_lattice_parts(_pro, consume_qfn_lattice_parts())
        # #1807: the improvement gate's record of this step's trade.
        from improvement_gate import consume_lap_history
        from protected_nets import persist_lap_history
        persist_lap_history(_pro, consume_lap_history())
        # --defer-audits: what this step left to a later route step, or the
        # cleared record of a step that ran what earlier ones left.
        from deferred_audits import consume as _consume_deferred
        from protected_nets import persist_deferred_audits
        persist_deferred_audits(_pro, _consume_deferred())
        if same_net_pad_clearance is not None and same_net_pad_clearance > 0:
            persist_same_net_pad_clearance(_pro, same_net_pad_clearance)
        from kicad_ipc_adapter import keep_live_records
        keep_live_records(_pro)
    except Exception:
        pass


def _live_step_board(pcb_data, results_data):
    """``(board, segs, vias)``: the board the step's copper was drawn on --
    the routed PCBData without the copper this step removed, as a namespace
    the copper-to-hole census reads -- and the copper the step drew."""
    segs, vias = [], []
    for result in results_data.get('results', []):
        segs.extend(result.get('new_segments', []))
        vias.extend(result.get('new_vias', []))
    segs.extend(results_data.get('all_swap_segments', []))
    vias.extend(results_data.get('all_swap_vias', []))
    from types import SimpleNamespace

    # The lock is in the key, as in the adapter's strips (strip_listed_tracks
    # and apply_routing_results' via strip): an unlocked strip target leaves
    # its locked twin.
    def _sk(s):
        a = (round(s.start_x, 4), round(s.start_y, 4))
        b = (round(s.end_x, 4), round(s.end_y, 4))
        return (min(a, b), max(a, b), s.layer, s.net_id,
                bool(getattr(s, 'locked', False)))

    def _vk(v):
        return (round(v.x, 4), round(v.y, 4), v.net_id,
                bool(getattr(v, 'locked', False)))
    _gone_s = {_sk(s) for s in results_data.get('segments_to_remove') or ()}
    _gone_v = {_vk(v) for v in results_data.get('vias_to_remove') or ()}
    pcb = SimpleNamespace(
        segments=[s for s in pcb_data.segments if _sk(s) not in _gone_s],
        vias=[v for v in pcb_data.vias if _vk(v) not in _gone_v],
        footprints=pcb_data.footprints,
        board_info=pcb_data.board_info)
    return pcb, segs, vias


def live_micro_via_rule(pcb_data, board, results_data, clearance):
    """#1842: the GUI twin of fix_project_for_output's micro via rule: the
    micro vias of the board as this step leaves it (the routed PCBData and
    the copper the step drew) held by `fix_kicad_drc_settings.
    MICRO_VIA_RULE` in the `.kicad_dru` beside the board file, against the
    minimums the project declares before this step's writeback --
    `write_micro_via_rule`, the writer both fronts call. The IPC twin of
    main's helper: the board path comes from the adapter (`board` unused),
    and the declared minimums from the project file, read the way the
    writeback reads them (`declared_project_rule`), since kipy cannot read
    the live design settings. The file on disk still holds the copper from
    before this step, so fix_project_for_output's own file read cannot see
    this step's micro vias. Called before `apply_drc_settings_fix`, under
    the same "Fix DRC settings" gate."""
    try:
        from kicad_ipc_adapter import get_board_full_path
        path = get_board_full_path() or ''
        if not path:
            return None
        from fix_kicad_drc_settings import declared_project_rule, write_micro_via_rule
        pcb, segs, vias = _live_step_board(pcb_data, results_data)
        if not any(getattr(v, 'via_type', None) == 'micro' for v in list(pcb.vias) + vias):
            return None
        from types import SimpleNamespace
        after = SimpleNamespace(segments=list(pcb.segments) + segs,
                                vias=list(pcb.vias) + vias,
                                footprints=pcb.footprints, board_info=pcb.board_info)
        rules = {}
        for key in ('min_via_annular_width', 'min_hole_clearance'):
            v = declared_project_rule(path, key)
            if v is not None:
                rules[key] = v
        return write_micro_via_rule(after, path, rules, clearance)
    except Exception as e:                                  # noqa: BLE001
        print(f"(micro via rule not written: {e})")
        return None


def held_hole_clearance_live(pcb_data, board, results_data, clearance):
    """The copper-to-hole floor to write for this step (#1369): the board's
    declared hole clearance the engine held
    (``obstacle_map.declared_hole_clearance`` on the PCBData it routed),
    lowered only to what the copper this step drew needs
    (``fix_kicad_drc_settings.step_copper_to_hole``) -- the GUI twin of
    route_diff.py's ``step_hole_clearance``, shared by the differential and
    route tabs (#1493). None (write the copper clearance, as before) when
    the board declares none. The IPC twin of main's helper: the board path
    comes from the adapter, so `board` is unused."""
    try:
        from obstacle_map import declared_hole_clearance
        from fix_kicad_drc_settings import (step_copper_to_hole,
                                            held_hole_clearance)
        from kicad_ipc_adapter import get_board_full_path
        held, _src = declared_hole_clearance(pcb_data,
                                             get_board_full_path() or None)
        if not held or clearance is None or held <= clearance:
            return None
        pcb, segs, vias = _live_step_board(pcb_data, results_data)
        # (#1842: a micro via's pairs are left out -- their rule's)
        step_min = step_copper_to_hole(pcb, segs, vias, held, clearance)
        v = held_hole_clearance(held, clearance, step_min)
        # #1493: a floor written under the one held is ledgered, as the CLI's
        # step_hole_clearance ledgers it
        if v is not None and v < float(held) - 1e-6:
            from fab_tiers import note_narrowing
            note_narrowing(None, 'hole_clearance', float(held), v,
                           "copper-to-hole floor written under the board's own: "
                           "this step's copper sits closer to a foreign hole")
        return v
    except Exception as e:                                  # noqa: BLE001
        print(f"(copper-to-hole floor: {e}; following the copper clearance)")
        return None


def _dict_results(tracks, vias):
    """An engine's track and via DICTS as the results_data the live
    helpers read."""
    from kicad_parser import Segment, Via
    segs = [Segment(start_x=t['start'][0], start_y=t['start'][1],
                    end_x=t['end'][0], end_y=t['end'][1], width=t['width'],
                    layer=t['layer'], net_id=t['net_id']) for t in tracks]
    new_vias = [Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                    layers=list(v.get('layers') or ['F.Cu', 'B.Cu']),
                    net_id=v['net_id'],
                    # #1842: a via of a span keeps its type (a micro via's
                    # pairs are its rule's, micro_via_floors)
                    via_type=v.get('via_type') or 'through') for v in vias]
    return {'results': [{'new_segments': segs, 'new_vias': new_vias}]}


def live_micro_via_rule_dicts(pcb_data, board, tracks, vias, clearance):
    """:func:`live_micro_via_rule` for a tab whose copper is the engine's
    track and via DICTS (the fanout and Planes tabs)."""
    return live_micro_via_rule(pcb_data, board, _dict_results(tracks, vias), clearance)


def held_hole_clearance_dicts(pcb_data, board, tracks, vias, clearance):
    """:func:`held_hole_clearance_live` for a tab whose copper is the
    engine's track and via DICTS (the fanout tab, #1568; the Planes tab,
    #1577) rather than routing results."""
    return held_hole_clearance_live(pcb_data, board, _dict_results(tracks, vias),
                                    clearance)


class StdoutRedirector:
    """Redirects stdout to a callback function while preserving original output."""

    #: Each thread's last redirector, so that it outlives the print() at work
    #: on it. KiCad's Python holds only a borrowed reference to sys.stdout
    #: during a print: a worker that puts the old stdout back while the UI
    #: thread prints freed the redirector between two writes of one print, and
    #: KiCad went down with it.
    _printing = threading.local()

    def __init__(self, callback, original_stdout):
        self.callback = callback
        self.original = original_stdout
        while _log_notes:
            self.write(_log_notes.pop(0) + '\n')

    def write(self, text):
        if text:
            # Write to original stdout. Guard against a non-ASCII glyph (arrows,
            # Ω, ...) that a cp1252 Windows console can't encode, so a log line
            # never crashes the run (issue #152, GUI analog of route.py's UTF-8
            # reconfigure).
            if self.original:
                try:
                    self.original.write(text)
                except UnicodeEncodeError:
                    enc = getattr(self.original, 'encoding', None) or 'ascii'
                    self.original.write(text.encode(enc, errors='replace').decode(enc, errors='replace'))
            # Also send to callback (the wx log control handles Unicode fine)
            self.callback(text)
        # (last: the redirector this one writes on to has noted itself)
        self._printing.on = self

    def flush(self):
        if self.original:
            self.original.flush()
