"""
KiCad Routing Tools - Autorouter sub-tab (Auto tab notebook).

Runs the CLI's `py_router/autoroute.py` -- the deterministic chain it builds
from the board itself (fine-pitch parts aligned to the routing grid,
planes, fanouts, decap clearance, diff pairs, route passes) -- as a subprocess on a SNAPSHOT of the open board, and shows what it
is doing from the machine-readable lines it prints:

  AUTOROUTE_PLAN      -> the Plan pane (design rules and where they came
                         from, planes, the parts fanned out and the ones not,
                         with why) and one checklist row per planned step
  AUTOROUTE_STEP      -> a row's state (pending / running with its time
                         ticking / done / failed / skipped), its result, and
                         the rows the run adds (a fanout's next rung, a re-fan,
                         under the row with_bus the steps of a second chain,
                         autoroute.WithTheBuses)
  AUTOROUTE_DECISION  -> what the chain chose about a step and why (the rung
                         kept, a route pass kept or not)
  AUTOROUTE_OUTPUT    -> the best board so far, which stands at the output:
                         what Apply takes from a run that is stopped
  AUTOROUTE_SUMMARY   -> the shipped board, its open nets and DRC

Selecting a row shows its command line, decisions, summary and log tail. The
run is the CLI's own, so the tab and a terminal get the same board; "Apply
Result to Board" then makes the open board match it (result_apply): footprint
poses, tracks and vias, zones with their fills, and the design rules.

The UI thread never blocks: a reader thread queues the child's stdout, a
250 ms wx timer drains it. Stop kills the child's whole process group (every
step runs as its own process under it).
"""

import json
import os
import queue
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
import time

import wx

from . import bus_progress as bp
from .gui_utils import fill_list

PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(PLUGIN_DIR)
_ENGINE_DIR = os.path.join(ROOT_DIR, 'py_router')
if os.path.isdir(_ENGINE_DIR) and _ENGINE_DIR not in sys.path:
    sys.path.insert(0, _ENGINE_DIR)

AUTOROUTE_SCRIPT = os.path.join(_ENGINE_DIR, 'autoroute.py')

#: The CLI's defaults, read from the CLI so the two cannot drift.
try:
    import autoroute as _AR
    DEFAULT_EFFORT_FACTOR = _AR.EFFORT_FACTOR
    DEFAULT_PLANE_LAYER_COST = _AR.PLANE_LAYER_COST
except Exception:                                               # noqa: BLE001
    DEFAULT_EFFORT_FACTOR, DEFAULT_PLANE_LAYER_COST = 2.0, -1.0
#: Whether the chain runs with the bus step where nobody says so (it does not), the one constant both fronts read.
import routing_defaults as _RD                                  # noqa: E402
DEFAULT_BUS_STEP = 'on' if _RD.BUS_STEP else 'off'
#: When the bus step runs: what is saved, what the tab says, what the CLI is told
BUS_STEP_CHOICES = (('off', "Off", '--no-bus-step'),
                    ('on', "From the start (--bus-step)", '--bus-step'),
                    ('too', "A second time with it, the better board ships (--bus-step-too)", '--bus-step-too'))


def bus_step_choice(saved):
    """The key of BUS_STEP_CHOICES that a SAVED setting stands for. It was a box once: ticked, from the start; empty, the default. What was saved as `by_itself` nobody had
    chosen, as a rule: it stood there as the tab opened, for a few days, and is the default too"""
    if isinstance(saved, bool):
        return 'on' if saved else DEFAULT_BUS_STEP
    return saved if saved in [key for key, *_more in BUS_STEP_CHOICES] else DEFAULT_BUS_STEP


def _drc_text(g):
    """A grade's DRC count as the CLI's own lines say it (#2060): at relaxed
    rules when a class was lowered, and the .kicad_dru rules not graded."""
    try:
        return _AR.drc_phrase(g).replace(' DRC', ' real DRC', 1)
    except Exception:                                           # noqa: BLE001
        return f"{g.get('drc')} real DRC"

EVENT_TOKENS = ('AUTOROUTE_PLAN', 'AUTOROUTE_STEP', 'AUTOROUTE_DECISION',
                'AUTOROUTE_OUTPUT', 'AUTOROUTE_SUMMARY', 'AUTOROUTE_ANALYSIS')

_STATE_COLOURS = {
    'running': wx.Colour(0, 90, 200),
    'done': wx.Colour(0, 120, 0),
    'failed': wx.Colour(190, 0, 0),
    'skipped': wx.Colour(120, 120, 120),
    'pending': wx.Colour(80, 80, 80),
}

#: What a step of a kind takes beside the others, for the bar (measured on
#: boards of 24 to 340 nets: a fan-out or a last step seconds, the route steps
#: most of the run, the bus step as long as all of them); 1 for the rest.
_STEP_WEIGHTS = {'route': 10, 'bus': 40, 'diff': 3}

_COLUMNS = (("#", 34), ("Step", 150), ("State", 96), ("Time", 56), ("Result", 420))

_LOG_TAIL_LINES = 14

#: Each run's work folder is a temp folder with this prefix; a new run keeps
#: the newest KEEP_RUNS - 1 earlier ones, so the folders do not pile up.
WORKDIR_PREFIX = 'krt_autoroute_'
KEEP_RUNS = 5


def _written_lately(folder, within=3600):
    """whether a file in FOLDER, at any depth, was written in the last hour: a
    run of another KiCad may be at work in it"""
    since = time.time() - within
    for root, _dirs, files in os.walk(folder):
        for name in files:
            try:
                if os.lstat(os.path.join(root, name)).st_mtime > since:
                    return True
            except OSError:
                pass
    return False


def _prune_workdirs(keep, prefix=WORKDIR_PREFIX):
    """The newest KEEP temp work folders named PREFIX* kept, and any that is
    still being written to; the rest removed."""
    try:
        root = tempfile.gettempdir()
        dirs = [os.path.join(root, d) for d in os.listdir(root)
                if d.startswith(prefix)]
        dirs = [d for d in dirs if os.path.isdir(d)]
        dirs.sort(key=lambda d: os.path.getmtime(d), reverse=True)
        for d in dirs[keep:]:
            if not _written_lately(d):
                shutil.rmtree(d, ignore_errors=True)
    except OSError:
        pass


def _fmt_secs(s):
    if s is None:
        return ""
    s = int(round(s))
    return f"{s // 60}:{s % 60:02d}"


def parse_event(line):
    """(token, payload) for one AUTOROUTE_* JSON line, else None."""
    for tok in EVENT_TOKENS:
        if line.startswith(tok + ': '):
            try:
                return tok, json.loads(line[len(tok) + 2:])
            except ValueError:
                return None
    return None


def python_for_subprocess():
    """A python that runs a CLI script: inside KiCad `sys.executable` is the
    pcbnew binary (deps_check solves this the same way)."""
    from .deps_check import _find_python_executable
    return _find_python_executable()


def _tail_file(path, n=_LOG_TAIL_LINES):
    try:
        with open(path, errors='replace') as fh:
            lines = [ln.rstrip('\n') for ln in fh.readlines()[-400:]]
    except OSError:
        return []
    return [ln for ln in lines if ln.strip()][-n:]


class AutorouteOptionsPanel(wx.Panel):
    """autoroute.py's options, the controls named after its params."""

    def __init__(self, parent):
        super().__init__(parent)
        grid = wx.FlexGridSizer(cols=2, vgap=6, hgap=8)
        self.finish = wx.CheckBox(self, label="Finish only (--finish)")
        self.finish.SetToolTip(
            "Only the final route passes and the last steps (supplies poured, "
            "lengths matched, switch nodes patched, power tracks widened, ground on every layer), on "
            "a board already prepared and routed: its pours are read as the planes, "
            "and the board itself is a candidate, so a pass ships only if it beats "
            "it. Its signal tracks stay as they are drawn.")
        grid.Add(self.finish, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.AddSpacer(0)
        grid.Add(wx.StaticText(self, label="Effort factor:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.effort_factor = wx.SpinCtrlDouble(
            self, min=0.0, max=100.0, initial=DEFAULT_EFFORT_FACTOR, inc=0.5, size=(80, -1))
        self.effort_factor.SetDigits(2)
        self.effort_factor.SetToolTip(
            "--effort-factor: a route pass after the first starts only while the "
            "router iterations spent, plus the last pass's again, stay within "
            "this many times the first pass's. A forecast, not a cap.")
        grid.Add(self.effort_factor, 0)
        grid.Add(wx.StaticText(self, label="Plane layer cost:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.plane_layer_cost = wx.SpinCtrlDouble(
            self, min=-10.0, max=10.0, initial=DEFAULT_PLANE_LAYER_COST, inc=0.5,
            size=(80, -1))
        self.plane_layer_cost.SetDigits(2)
        self.plane_layer_cost.SetToolTip(
            "--plane-layer-cost: the layer cost of every inner plane layer in the "
            "fanout and diff-pair steps, and of the ground planes in the first "
            "route pass (a layer of supplies alone is open to it at a "
            "price of its own). Negative keeps signals off "
            "the planes (each stays a solid reference; the later route passes may "
            "cross at 3.0); positive lets every step cross them. After a kept bus step, "
            "whose lanes cross the planes, a negative value is 3.0 in every step "
            "that follows, and 6.0 on the ground planes in the route passes. Not 0.")
        grid.Add(self.plane_layer_cost, 0)
        self.board_rules = wx.CheckBox(self, label="Board's own rules (--board-rules)")
        self.board_rules.SetToolTip(
            "Route to the board's declared rules, and leave them as they are: its "
            "Default net class's clearance, track width, via and diff-pair gap/width, "
            "held at its Board Setup minimums, every other class at its own, and a net "
            "that cannot complete there narrowed only down to those minimums "
            "(--escalation board). One that needs less stays open and is named with "
            "the rule.")
        grid.Add(self.board_rules, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.AddSpacer(0)
        self.floor_first = wx.CheckBox(self, label="Start at the fab floor (--floor-first)")
        self.floor_first.SetToolTip(
            "Start every step at the fab floor (the deepest tier) instead of the "
            "standard tier with the floor below it as the size rung the chain "
            "steps down to.")
        grid.Add(self.floor_first, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.AddSpacer(0)
        self.keep_placement = wx.CheckBox(self, label="Keep placement (--keep-placement)")
        self.keep_placement.SetToolTip(
            "No step moves a part: the decap step, which moves decoupling caps off "
            "the fanout copper, is not run, nor the step that nudges a fine-pitch "
            "part onto the routing grid (that board then routes on the fine grid), "
            "nor the bus step, which moves the parts by its arrays.")
        grid.Add(self.keep_placement, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.AddSpacer(0)
        grid.Add(wx.StaticText(self, label="Bus step (experimental):"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.bus_step = wx.Choice(self, choices=[label for _key, label, _flag in BUS_STEP_CHOICES])
        self.bus_step.SetSelection([key for key, *_more in BUS_STEP_CHOICES].index(DEFAULT_BUS_STEP))
        self.bus_step.SetToolTip(
            "On a board with a ball array, the bus step routes the buses it finds whole "
            "(awx/route_bus.py), after the planes and before every fanout; its arrays' "
            "fanouts then run only if it hands no bus on. It takes a minute to an "
            "hour and needs OR-Tools in KiCad's Python (Bus tab, Check Python); without it "
            "the run goes on without the step.\n"
            "Off: one chain, every array fanned out. From the start: one chain, with the step.\n"
            "A second time with it: the chain runs without the step, and on a board with a bus the whole "
            "chain runs once more with it; the better of the two boards ships. The first one can be applied "
            "meanwhile, after Stop.")
        grid.Add(self.bus_step, 0)
        self.match_lengths = wx.CheckBox(self, label="Match lengths (off: --no-match-lengths)")
        self.match_lengths.SetValue(True)
        self.match_lengths.SetToolTip(
            "On the routed board, match the nets of a length group by meanders in the ground "
            "left beside their tracks: those of the board's own length and skew rules "
            "(.kicad_dru), the byte lanes of its DDR memories, to arrive within 10 ps of "
            "their strobe, and the addresses within 25 ps of the clock, and the two lines of each fast "
            "differential pair (PCIe, HDMI, MIPI, LVDS, Ethernet ..) to within 0.1 mm of "
            "each other. A board with none of them has no such step.")
        grid.Add(self.match_lengths, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.AddSpacer(0)
        self.write_fill = wx.CheckBox(self, label="Write filled zones (--write-fill)")
        self.write_fill.SetToolTip(
            "Write the shipped board with its zones filled by KiCad's own filler, so "
            "it reads no phantom plane opens when opened or graded before a refill.")
        grid.Add(self.write_fill, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.AddSpacer(0)
        grid.Add(wx.StaticText(self, label="Net priority:"), 0, wx.ALIGN_CENTER_VERTICAL)
        self.net_priority = wx.TextCtrl(self, size=(160, -1))
        self.net_priority.SetToolTip(
            "--net-priority: NET_GLOB:N specs separated by spaces, e.g. "
            "'CLK*:10 USB_*:5' (default 0). A higher N is routed earlier and "
            "ripped later in every route step; rip-up stays on for every net. "
            "Empty = off.")
        grid.Add(self.net_priority, 0)
        self.SetSizer(grid)

    def get_config(self):
        return {'finish': self.finish.GetValue(),
                'effort_factor': self.effort_factor.GetValue(),
                'plane_layer_cost': self.plane_layer_cost.GetValue(),
                'board_rules': self.board_rules.GetValue(),
                'floor_first': self.floor_first.GetValue(),
                'keep_placement': self.keep_placement.GetValue(),
                'bus_step': BUS_STEP_CHOICES[max(0, self.bus_step.GetSelection())][0],
                'match_lengths': self.match_lengths.GetValue(),
                'write_fill': self.write_fill.GetValue(),
                'net_priority': self.net_priority.GetValue().strip()}

    def set_config(self, cfg):
        try:
            if 'finish' in cfg:
                self.finish.SetValue(bool(cfg['finish']))
            if 'effort_factor' in cfg:
                self.effort_factor.SetValue(float(cfg['effort_factor']))
            if 'plane_layer_cost' in cfg:
                self.plane_layer_cost.SetValue(float(cfg['plane_layer_cost']))
            for key in ('board_rules', 'floor_first', 'keep_placement', 'match_lengths', 'write_fill'):
                if key in cfg:
                    getattr(self, key).SetValue(bool(cfg[key]))
            if 'bus_step' in cfg:
                self.bus_step.SetSelection([key for key, *_more in BUS_STEP_CHOICES].index(bus_step_choice(cfg['bus_step'])))
            if 'net_priority' in cfg:
                self.net_priority.SetValue(str(cfg['net_priority'] or ''))
        except (TypeError, ValueError):
            pass  # a malformed saved dict must not break dialog restore

    def reset_to_defaults(self):
        self.set_config({'finish': False, 'effort_factor': DEFAULT_EFFORT_FACTOR,
                         'plane_layer_cost': DEFAULT_PLANE_LAYER_COST,
                         'board_rules': False, 'floor_first': False,
                         'keep_placement': False,
                         'bus_step': DEFAULT_BUS_STEP, 'match_lengths': True,
                         'write_fill': False, 'net_priority': ''})

    def cli_args(self):
        """The options as autoroute.py arguments; raises ValueError for one the
        CLI would refuse."""
        cfg = self.get_config()
        if cfg['plane_layer_cost'] == 0:
            raise ValueError("Plane layer cost must not be 0 (the CLI refuses it).")
        args = ['--effort-factor', f"{cfg['effort_factor']:g}",
                '--plane-layer-cost', f"{cfg['plane_layer_cost']:g}"]
        if cfg['finish']:
            args.append('--finish')
        if cfg.get('board_rules') and cfg.get('floor_first'):
            raise ValueError("Board's own rules and Start at the fab floor pick "
                             "different starting sizes (the CLI refuses both).")
        for key in ('board_rules', 'floor_first', 'keep_placement', 'write_fill'):
            if cfg.get(key):
                args.append('--' + key.replace('_', '-'))
        args += [flag for key, _label, flag in BUS_STEP_CHOICES if flag and key == cfg['bus_step']]
        if not cfg.get('match_lengths', True):
            args.append('--no-match-lengths')
        if cfg.get('net_priority'):
            from net_ordering import parse_net_priorities
            specs = cfg['net_priority'].split()
            parse_net_priorities(specs)      # ValueError: the CLI would refuse it
            args += ['--net-priority', *specs]
        return args


class AutorouteTab(wx.Panel):
    """The Autorouter sub-tab (see module docstring)."""

    def __init__(self, parent, board_filename, on_complete=None, append_log=None,
                 sync_pcb_data_callback=None, get_fix_drc=None):
        super().__init__(parent)
        self.board_filename = board_filename
        # The dialog's "Fix DRC settings after routing" box: Apply lowers the
        # live board's floors to the result's only when it is ticked (#693).
        self.get_fix_drc = get_fix_drc or (lambda: True)
        self.on_complete = on_complete
        self.append_log = append_log or (lambda text: None)
        self.sync_pcb_data_callback = sync_pcb_data_callback
        self._proc = None
        self._queue = None
        self._reader = None
        self._stopped = False
        # (a plan's run, its result still to be applied, and the plan's Stop)
        self._plan_run = self._apply_pending = self._cancel_requested = False
        self.workdir = None
        self.output = None
        self._reset_run_state()
        self._create_ui()
        self._timer = wx.Timer(self)
        self.Bind(wx.EVT_TIMER, self._on_tick, self._timer)
        self.Bind(wx.EVT_WINDOW_DESTROY, self._on_destroy)

    def _reset_run_state(self):
        self.rows = []              # one dict per checklist row
        self.between = None         # (what the run does between two steps, as it says it)
        self.plan = None
        self.summary = self.stands = None
        self.decisions = []
        self.other_lines = []       # the child's prose (and any traceback)
        self.returncode = None
        self.t_start = None
        self.t_end = None
        self._shown_row = None

    # ----------------------------------------------------------------- UI

    def _create_ui(self):
        sizer = wx.BoxSizer(wx.VERTICAL)
        top = wx.BoxSizer(wx.HORIZONTAL)
        left = wx.BoxSizer(wx.VERTICAL)

        plan_box = wx.StaticBox(self, label="Plan")
        plan_sizer = wx.StaticBoxSizer(plan_box, wx.VERTICAL)
        self.plan_text = wx.TextCtrl(self, style=wx.TE_MULTILINE | wx.TE_READONLY,
                                     size=(-1, 136))
        self.plan_text.SetValue(
            "Run Autorouter routes a snapshot of this board with py_router/"
            "autoroute.py: it reads the board, plans its chain (grid alignment, planes, "
            "fanouts, decap clearance, diff pairs, route passes) and shows it here.")
        plan_sizer.Add(self.plan_text, 1, wx.EXPAND | wx.ALL, 3)
        left.Add(plan_sizer, 0, wx.EXPAND)

        steps_box = wx.StaticBox(self, label="Steps")
        steps_sizer = wx.StaticBoxSizer(steps_box, wx.VERTICAL)
        self.step_list = wx.ListCtrl(self, style=wx.LC_REPORT | wx.LC_SINGLE_SEL)
        for i, (name, width) in enumerate(_COLUMNS):
            self.step_list.InsertColumn(i, name, width=width)
        self.step_list.SetToolTip(
            "One row per step autoroute planned, and each step it added while "
            "running. Select a row for its command line, decisions and log, "
            "shown below the run's summary.")
        self.step_list.Bind(wx.EVT_LIST_ITEM_SELECTED, self._on_row_selected)
        self.step_list.Bind(wx.EVT_SIZE, self._on_list_size)
        steps_sizer.Add(self.step_list, 3, wx.EXPAND | wx.ALL, 3)
        # ONE text box under the list, to the bottom: the run's summary, then
        # the selected step's details (command, decisions, grade, log tail).
        self.info_text = wx.TextCtrl(
            self, style=wx.TE_MULTILINE | wx.TE_READONLY | wx.TE_RICH2 | wx.HSCROLL)
        self.info_text.SetFont(wx.Font(11, wx.FONTFAMILY_TELETYPE,
                                       wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_NORMAL))
        steps_sizer.Add(self.info_text, 2, wx.EXPAND | wx.ALL, 3)
        drow = wx.BoxSizer(wx.HORIZONTAL)
        self.open_log_btn = wx.Button(self, label="Open Step Log")
        self.open_log_btn.SetToolTip("Open the selected step's full log")
        self.open_log_btn.Disable()
        drow.Add(self.open_log_btn, 0)
        steps_sizer.Add(drow, 0, wx.ALL, 3)
        left.Add(steps_sizer, 1, wx.EXPAND | wx.TOP, 6)
        self._summary_value = ""
        self._detail_value = ""
        self._detail_error = False
        self._render_info()
        top.Add(left, 1, wx.EXPAND | wx.RIGHT, 8)

        ctrl_box = wx.StaticBox(self, label="Autorouter")
        ctrl_sizer = wx.StaticBoxSizer(ctrl_box, wx.VERTICAL)
        self.options = AutorouteOptionsPanel(self)
        ctrl_sizer.Add(self.options, 0, wx.ALL, 5)
        ctrl_sizer.Add(wx.StaticLine(self), 0, wx.EXPAND | wx.ALL, 5)
        self.run_btn = wx.Button(self, label="Run Autorouter")
        self.run_btn.SetToolTip(
            "Run py_router/autoroute.py on a snapshot of this board, in a temp "
            "folder; the open board is not touched until Apply.")
        ctrl_sizer.Add(self.run_btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        self.stop_btn = wx.Button(self, label="Stop")
        self.stop_btn.SetToolTip("Stop the run (kills the autorouter and its steps).")
        self.stop_btn.Disable()
        ctrl_sizer.Add(self.stop_btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        ctrl_sizer.Add(wx.StaticLine(self), 0, wx.EXPAND | wx.ALL, 5)
        self.apply_btn = wx.Button(self, label="Apply Result to Board")
        self.apply_btn.SetToolTip(
            "Make the open board match the shipped result: footprint poses, "
            "tracks and vias, zones with their fills, and the design rules. "
            "Lists every change and asks first.")
        self.apply_btn.Disable()
        ctrl_sizer.Add(self.apply_btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        self.open_folder_btn = wx.Button(self, label="Open Folder")
        self.open_folder_btn.SetToolTip("Open the run's work folder (every step's "
                                        "board and log, and plan.json)")
        self.open_folder_btn.Disable()
        ctrl_sizer.Add(self.open_folder_btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        ctrl_sizer.AddStretchSpacer(1)
        # The About tab's Donate button, sized to this column.
        from .about_tab import donate_button
        self.donate_btn = donate_button(self, size=(160, 40), point_boost=3)
        ctrl_sizer.Add(self.donate_btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        ctrl_sizer.Add(wx.StaticLine(self), 0, wx.EXPAND | wx.ALL, 5)
        self.close_btn = wx.Button(self, label="Close")
        self.close_btn.SetToolTip("Close dialog")
        ctrl_sizer.Add(self.close_btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        top.Add(ctrl_sizer, 0, wx.EXPAND)
        sizer.Add(top, 1, wx.EXPAND | wx.ALL, 8)

        self.progress_bar = wx.Gauge(self, range=100)
        sizer.Add(self.progress_bar, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 8)
        status_row = wx.BoxSizer(wx.HORIZONTAL)
        status_row.Add(wx.StaticText(self, label="Status:"), 0,
                       wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.status_text = wx.TextCtrl(self, value="Ready", style=wx.TE_READONLY)
        status_row.Add(self.status_text, 1, wx.EXPAND)
        sizer.Add(status_row, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 8)
        self.SetSizer(sizer)

        self.run_btn.Bind(wx.EVT_BUTTON, self._on_run)
        self.stop_btn.Bind(wx.EVT_BUTTON, self._on_stop)
        self.apply_btn.Bind(wx.EVT_BUTTON, self._on_apply)
        self.open_folder_btn.Bind(wx.EVT_BUTTON, lambda e: self._launch(self.workdir))
        self.open_log_btn.Bind(wx.EVT_BUTTON, self._on_open_log)
        self.close_btn.Bind(wx.EVT_BUTTON, self._on_close)

    def set_status(self, text):
        self.status_text.SetValue(text)
        self.status_text.SetToolTip(text)

    # Settings persistence / resets (the options panel's).
    def get_config(self):
        return self.options.get_config()

    def set_config(self, cfg):
        self.options.set_config(cfg)

    def reset_to_defaults(self):
        self.options.reset_to_defaults()

    @staticmethod
    def _launch(path):
        if path and os.path.exists(path):
            wx.LaunchDefaultApplication(path)

    # ------------------------------------------------------------- the run

    def is_running(self):
        return self._proc is not None

    def is_busy(self):
        return self.is_running() or self._apply_pending

    def run_for_plan(self, given=None, same_net_pad_clearance=None):
        """The plan executor's invoke: the chain's last steps (--finish) on
        the board the plan has routed; when they end, their result is applied
        with no question asked and the step marked produced. GIVEN: the board
        as it was before the plan, whose tracks stay as they are drawn.
        SAME_NET_PAD_CLEARANCE: the step's own value (#581); None sends no
        flag, so the board's recorded value holds."""
        from .gui_utils import PLAN_STEP_PRODUCED
        setattr(self, PLAN_STEP_PRODUCED, False)
        extra = ['--finish', *(['--given', given] if given else [])]
        if same_net_pad_clearance is not None:
            extra.append(f'--same-net-pad-clearance={same_net_pad_clearance}')
        self._plan_run = self.run(extra)

    def _snapshot(self, workdir):
        """Write the board to WORKDIR/input.kicad_pcb with its project
        siblings; returns the path, or raises (child_run.snapshot_board)."""
        from .child_run import snapshot_board
        return snapshot_board(workdir, self.board_filename)

    def _on_run(self, event):
        self.run()

    def run(self, extra=()):
        """The autorouter as a child on a snapshot of the open board, with the
        tab's options and EXTRA; whether it started."""
        if self.is_running():
            return False
        try:
            args = self.options.cli_args()
        except ValueError as e:
            self.set_status(str(e))
            return False
        args = [a for a in args if a != '--finish' or a not in extra] + list(extra)
        if not os.path.isfile(AUTOROUTE_SCRIPT):
            self.set_status(f"Autorouter not found: {AUTOROUTE_SCRIPT}")
            return False
        self._reset_run_state()
        self.step_list.DeleteAllItems()
        self._summary_value = ""
        self._detail_value = ""
        self._detail_error = False
        self._render_info()
        self.apply_btn.Disable()
        self.open_log_btn.Disable()
        self.progress_bar.SetValue(0)
        _prune_workdirs(KEEP_RUNS - 1)
        self.workdir = tempfile.mkdtemp(prefix=WORKDIR_PREFIX)
        try:
            staged = self._snapshot(self.workdir)
        except Exception as e:                                  # noqa: BLE001
            self.set_status(f"Could not snapshot the board: {e}")
            return False
        self.output = os.path.join(self.workdir, 'routed.kicad_pcb')
        self.argv = [python_for_subprocess(), '-u', '-X', 'utf8', AUTOROUTE_SCRIPT,
                     staged, self.output] + args
        # (progress_env: each step prints its engine's progress as KRT_PROGRESS
        # lines into its log, which _poll_tails follows for the running row)
        from .child_run import progress_env
        env = progress_env(dict(os.environ, PYTHONUNBUFFERED='1'))
        kw = {}
        if os.name == 'nt':
            kw['creationflags'] = subprocess.CREATE_NEW_PROCESS_GROUP
        else:
            kw['start_new_session'] = True
        # (no App Nap while it runs -- its polls and the tab's own work: app_nap; ended in _finished)
        from . import app_nap
        app_nap.hold(self, 'KiCad Routing Tools: autorouter')
        try:
            self._proc = subprocess.Popen(
                self.argv, cwd=self.workdir, env=env, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, encoding='utf-8',
                errors='replace', bufsize=1, **kw)
        except OSError as e:
            self._proc = None
            app_nap.release(self)
            self.set_status(f"Could not start the autorouter: {e}")
            return False
        self._stopped = self._cancel_requested = False
        self.t_start = time.time()
        self._queue = queue.Queue()
        self._reader = threading.Thread(target=self._read, args=(self._proc, self._queue),
                                        daemon=True)
        self._reader.start()
        self.run_btn.Disable()
        self.stop_btn.Enable()
        self.open_folder_btn.Enable()
        self.plan_text.SetValue("Analysing the board...")
        self.set_status(f"Autorouter started on a snapshot in {self.workdir}")
        self.append_log("Autorouter: " + " ".join(shlex.quote(a) for a in self.argv) + "\n")
        self._timer.Start(250)
        return True

    def _read(self, proc, q):
        """Reader thread: the child's stdout line by line into Q, then None.
        The whole stream is kept in the work folder as autoroute.log."""
        log = None
        try:
            log = open(os.path.join(self.workdir, 'autoroute.log'), 'w',
                       encoding='utf-8')
        except OSError:
            pass
        try:
            for line in proc.stdout:
                if log:
                    log.write(line)
                q.put(line.rstrip('\n'))
        finally:
            if log:
                log.close()
            proc.wait()
            q.put(None)

    def _on_stop(self, event):
        if not self.is_running():
            return
        self._stopped = True
        self.set_status("Stopping the autorouter...")
        from .child_run import stop_tree
        stop_tree(self._proc)
        self.stop_btn.Disable()

    def _on_tick(self, event):
        if not self:
            return
        if self._cancel_requested and not self._stopped:
            self._on_stop(None)
        done = False
        q = self._queue
        while q is not None:
            try:
                line = q.get_nowait()
            except queue.Empty:
                break
            if line is None:
                done = True
                break
            self._handle_line(line)
        self._poll_tails()
        self._refresh_list()
        if self._shown_row is not None and self._shown_row < len(self.rows) and \
                self.rows[self._shown_row]['state'] == 'running':
            self._show_row(self._shown_row)
        self._update_status()
        if done:
            self._finished()

    def _poll_tails(self):
        """Read what a running step's events file (the bus step's), or its log,
        gained; True when a row's live line changed."""
        now = time.time()
        changed = False
        for row in self.rows:
            tail = row.get('tail')
            if tail is not None and row.get('state') == 'running' and tail.poll():
                row['live'], row['frac'] = tail.live(now), tail.model.fraction()
                changed = True
            pt = row.get('ptail')
            if pt is not None and row.get('state') == 'running' and pt.poll():
                from .gui_utils import progress_view
                pct, row['live'] = progress_view(*pt.report)
                row['frac'] = None if pct is None else pct / 100.0
                changed = True
        return changed

    # ------------------------------------------------------------ events

    def _handle_line(self, line):
        ev = parse_event(line)
        if ev is None:
            from progress_stages import parse_line
            said = parse_line(line)
            if said is not None:
                # (its grading, mostly: of the step it still counts as running, or between two)
                self.between = said[2]
                for row in self.rows:
                    if row.get('state') == 'running' and row.get('tool') != 'chain':
                        row['live'] = said[2]
                return True
            if line.strip():
                self.other_lines.append(line)
                self.append_log(line + "\n")
            return False
        tok, p = ev
        if tok == 'AUTOROUTE_PLAN':
            self.plan = p
            self.plan_text.SetValue(self._plan_text(p))
            self.rows = [dict(r, state='pending', planned=True, parent=None)
                         for r in p.get('steps') or []]
            return True
        if tok == 'AUTOROUTE_STEP':
            return self._on_step(p)
        if tok == 'AUTOROUTE_DECISION':
            self.decisions.append(p)
            row = self._row(p.get('tag'))
            if row is not None:
                row.setdefault('decisions', []).append(p)
            return True
        if tok == 'AUTOROUTE_OUTPUT':
            self.stands = p
            return True
        if tok == 'AUTOROUTE_SUMMARY':
            self.summary = p
            return True
        return False

    def _row(self, tag):
        return next((r for r in self.rows if r.get('tag') == tag), None)

    def _on_step(self, p):
        tag = p.get('tag')
        row = self._row(tag)
        if row is None:
            # A step the plan did not list: placed after its parent's rows.
            row = {'tag': tag, 'tool': p.get('tool'), 'what': '', 'why': '',
                   'optional': False, 'planned': False, 'parent': p.get('parent'),
                   'state': 'pending'}
            parent = p.get('parent')
            at = len(self.rows)
            if parent:
                idx = [i for i, r in enumerate(self.rows)
                       if r.get('tag') == parent or r.get('parent') == parent]
                if idx:
                    at = idx[-1] + 1
            self.rows.insert(at, row)
        state = p.get('state')
        row['state'] = state
        if p.get('events') and row.get('tail') is None:
            # (the bus step: its progress events, followed while it runs)
            row['tail'] = bp.EventsTail(p['events'])
        elif state == 'running' and p.get('log') and row.get('tail') is None:
            # (any other step: its engine's progress lines in its log)
            from .child_run import ProgressTail
            row['ptail'] = ProgressTail(p['log'])
        if state != 'running' and row.get('tail') is not None:
            row['tail'].finish(time.time(), 'the step ended')
            row['live'] = None
        if state != 'running' and row.get('ptail') is not None:
            row['ptail'] = None
            row['live'] = None
            row['frac'] = None
        self.between = None
        for k in ('n', 'cmd', 'log', 'board', 'input', 'rc', 'seconds', 'summary',
                  'result', 'error_tail', 'grade', 'kept', 'reason', 'iterations', 'first_seconds'):
            if k in p:
                row[k] = p[k]
        if state == 'running':
            row['t0'] = time.time()
        if state == 'skipped':
            row['result'] = 'skipped: ' + (p.get('reason') or '')
        if p.get('steps'):
            # (a second chain: what it means to run stands under its row, and the bar, all but full, goes back to where the run is now)
            at = self.rows.index(row) + 1
            self.rows[at:at] = [dict(r, state='pending', planned=True, parent=tag) for r in p['steps']]
            self.progress_bar.SetValue(int(100 * self._done()))
        return True

    # ----------------------------------------------------------- display

    def _plan_text(self, p):
        r = p.get('rules') or {}
        lines = [
            f"{'Finish only (--finish)' if p.get('mode') == 'finish' else 'Full chain'} "
            f"on {p.get('n_nets', '?')} nets, {len(p.get('layers') or [])} copper layers"
            + ("; congested: deeper rip-up" if p.get('congested') else ""),
            f"Design rules: clearance {r.get('clearance')} mm, track {r.get('track')} mm, "
            f"via {r.get('via')}/{r.get('drill')} mm (fine {r.get('fine_via')}/"
            f"{r.get('fine_drill')}), grid {r.get('grid')} mm -- {p.get('rules_why', '')}",
        ]
        planes = p.get('planes') or []
        lines.append("Planes: " + (", ".join(f"{n} on {lay}" for n, lay in planes)
                                   if planes else "none"))
        bus_line = bp.plan_bus_line(p.get('bus'))
        if bus_line:
            lines.append(bus_line)
        parts = p.get('parts') or []
        line = "Fan out: " + (", ".join(f"{ref} ({tool} {pitch:g} mm)"
                                        for ref, tool, pitch in parts) if parts else "none")
        nf = p.get('not_fanned') or []
        if nf:
            line += "; not fanned out: " + ", ".join(
                f"{d['ref']} ({d['pads']} pads: {d['why']})" for d in nf[:6]) + \
                (" ..." if len(nf) > 6 else "")
        lines.append(line)
        pairs = p.get('pair_nets') or []
        if pairs:
            lines.append(f"Diff pairs: {len(pairs) // 2} -- " + ", ".join(
                f"{pairs[i]}/{pairs[i + 1]}" for i in range(0, min(len(pairs), 8) - 1, 2))
                + (" ..." if len(pairs) > 8 else ""))
        pn = p.get('power_nets') or []
        if pn:
            lines.append("Power nets: " + ", ".join(pn[:10]) + (" ..." if len(pn) > 10 else ""))
        if p.get('unselectable'):
            lines.append("Left out (no pattern selects them alone): "
                         + ", ".join(p['unselectable']))
        return "\n".join(lines)

    def _state_label(self, row):
        st = row.get('state')
        if st == 'pending':
            return 'optional' if row.get('optional') else 'pending'
        if st == 'failed':
            return 'FAILED'
        if st == 'done' and self.summary and self.summary.get('final_tag') == row.get('tag'):
            return 'done, shipped'
        return st or ''

    def _elapsed(self, row):
        if row.get('state') == 'running' and row.get('t0'):
            return time.time() - row['t0']
        return row.get('seconds')

    def _row_result(self, row):
        if row.get('state') == 'running' and row.get('live'):
            return row['live']
        res = row.get('result') or ''
        if row.get('state') == 'pending' and not res:
            res = row.get('what') or ''
        for d in row.get('decisions') or ():
            res = (res + '; ' if res else '') + 'decision: ' + d.get('why', '')
        return res

    def _on_list_size(self, event):
        """The Result column takes the width the others leave."""
        event.Skip()
        lst = self.step_list
        rest = sum(lst.GetColumnWidth(i) for i in range(lst.GetColumnCount() - 1))
        lst.SetColumnWidth(lst.GetColumnCount() - 1,
                           max(_COLUMNS[-1][1], lst.GetClientSize().width - rest - 4))

    def _refresh_list(self):
        fill_list(self.step_list, [
            ((str(row.get('n') or ''), ('   ' if row.get('parent') else '') + (row.get('tag') or ''),
              self._state_label(row), _fmt_secs(self._elapsed(row)), self._row_result(row)),
             _STATE_COLOURS.get(row.get('state'))) for row in self.rows])

    def _counts(self):
        c = {'done': 0, 'failed': 0, 'skipped': 0, 'running': 0, 'pending': 0}
        for r in self.rows:
            c[r.get('state', 'pending')] = c.get(r.get('state', 'pending'), 0) + 1
        return c

    def _done(self):
        """How far the run is, 0..1: its steps ended and the running one's own
        fraction, each weighed by what such a step takes beside the others."""
        whole = done = 0.0
        for r in self.rows:
            w = _STEP_WEIGHTS.get(r.get('tool'), 1)
            whole += w
            st = r.get('state')
            done += w * ((r.get('frac') or 0.0) if st == 'running' else st != 'pending')
        return done / whole if whole else 0.0

    def _update_status(self):
        if not self.is_running() or self._stopped:
            return
        c = self._counts()
        running = [r for r in self.rows if r.get('state') == 'running']
        # (a second chain: its row runs as long as its steps do)
        again = next((r for r in running if r.get('tool') == 'chain'), None)
        running = [r for r in running if r is not again]
        # (never back: a step the plan did not list makes the whole longer)
        self.progress_bar.SetValue(max(self.progress_bar.GetValue(), int(100 * self._done())))
        el = _fmt_secs(time.time() - (self.t_start or time.time()))
        if running:
            r = running[0]
            what = f"running {r['tag']} ({_fmt_secs(self._elapsed(r))})"
            if r.get('ptail') is not None and r.get('live'):
                what += f": {r['live']}"
        elif self.plan is None:
            what = "analysing the board"
        else:
            what = self.between or "between two steps"
        if again:
            what = f"the second chain, with the bus step (the first has taken {_fmt_secs(again.get('first_seconds'))}): {what}"
        self.set_status(f"{el} -- {what}; {c['done']} done, {c['failed']} failed, "
                        f"{c['skipped']} skipped, {c['pending']} to go")

    def _render_info(self):
        """The box under the steps: the run's summary, then the selected
        step's details; a hint while neither exists. Rewritten only on a
        change, so the timer's refresh does not reset the scroll position."""
        parts = [t for t in (self._summary_value, self._detail_value) if t]
        text = "\n\n".join(parts) if parts else (
            "Select a step for its command line, decisions, grade and log.")
        if self.info_text.GetValue() == text:
            return
        self.info_text.SetValue(text)
        if self._detail_error and self._detail_value:
            start = len(self._summary_value) + 2 if self._summary_value else 0
            first = self._detail_value.split("\n", 1)[0]
            self.info_text.SetStyle(start, start + len(first),
                                    wx.TextAttr(wx.Colour(190, 0, 0)))

    def _on_row_selected(self, event):
        self._show_row(event.GetIndex())

    def _show_row(self, i):
        if i is None or i >= len(self.rows):
            return
        self._shown_row = i
        row = self.rows[i]
        out = [f"{row.get('tag')}" + (f" -- {row['what']}" if row.get('what') else "")]
        st = row.get('state')
        line = f"State: {self._state_label(row)}"
        if self._elapsed(row) is not None:
            line += f", {self._elapsed(row):.1f} s"
        if row.get('rc') is not None:
            line += f", exit code {row['rc']}"
        out.append(line)
        if row.get('why'):
            out.append(f"Why: {row['why']}")
        if row.get('parent'):
            out.append(f"Added by the run under: {row['parent']}")
        if row.get('result'):
            out.append(f"Result: {row['result']}")
        for d in row.get('decisions') or ():
            out.append(f"Decision: {'kept' if d.get('kept') else 'not kept'} -- {d.get('why')}")
        g = row.get('grade')
        if g:
            out.append(f"Grade: {g.get('open')} open net(s), {_drc_text(g)}"
                       + (f"; open: {', '.join(g.get('open_nets')[:12])}"
                          if g.get('open_nets') else ""))
            for item in (g.get('drc_items') or [])[:10]:
                out.append(f"  DRC: {item}")
        if row.get('summary'):
            out.append("Summary: " + ", ".join(f"{k}={v}" for k, v in row['summary'].items()))
        if row.get('cmd'):
            out.append("Command: " + " ".join(shlex.quote(str(a)) for a in row['cmd']))
        if row.get('log'):
            out.append(f"Log: {row['log']}")
        if row.get('tail') is not None and row['tail'].model.latest is not None:
            out.append("--- the bus step's progress ---")
            out += row['tail'].lines(time.time())
        if row.get('error_tail'):
            out.append("--- error: the last lines of its log ---")
            out += row['error_tail']
        elif row.get('log') and st in ('running', 'done'):
            tail = _tail_file(row['log'])
            if tail:
                out.append("--- log tail ---")
                out += tail
        self._detail_value = "\n".join(out)
        self._detail_error = bool(row.get('error_tail'))
        self._render_info()
        self.open_log_btn.Enable(bool(row.get('log')) and os.path.isfile(row.get('log') or ''))

    def _on_open_log(self, event):
        if self._shown_row is not None and self._shown_row < len(self.rows):
            self._launch(self.rows[self._shown_row].get('log'))

    # ------------------------------------------------------------ finish

    def _finished(self):
        from . import app_nap
        app_nap.release(self)
        self._timer.Stop()
        proc, self._proc = self._proc, None
        self.returncode = proc.returncode if proc is not None else None
        self.t_end = time.time()
        self._queue = None
        self.run_btn.Enable()
        self.stop_btn.Disable()
        self.progress_bar.SetValue(100 if self.returncode == 0 else 0)
        # A row still running when the process ended was cut off.
        for r in self.rows:
            if r.get('state') == 'running':
                r['state'] = 'failed'
                r['result'] = ('stopped' if self._stopped else
                               'the autorouter ended while the step ran')
        self._refresh_list()
        el = _fmt_secs(self.t_end - (self.t_start or self.t_end))
        s = self.summary or {}
        ok = (self.returncode == 0 and s.get('output') and os.path.isfile(s['output']))
        if self._stopped:
            b = self.stands or {}
            ok = bool(b) and os.path.isfile(b['output'])
            if ok:
                # (the best board of the passes that had ended, without the steps after it)
                self.summary = dict(b, final_tag=b['tag'], final_step='the best board so far')
                self.set_status(f"Stopped after {el}. The best board so far, {b['tag']}: {b['open']} open net(s), "
                                f"{_drc_text(b)}. Review, then Apply Result to Board, or run it again.")
                self._summary_value = (f"Stopped before it was done. {self._final_summary(self.summary)}")
            else:
                self.set_status(f"Stopped after {el}; the work folder keeps what ran.")
                self._summary_value = "Stopped before a route pass had ended: no result to apply."
            self._render_info()
        elif ok:
            chains = s.get('chains') or {}
            self.set_status(
                f"Finished in {el}: shipped {s.get('final_tag')} -- "
                f"{s.get('open')} open net(s), {_drc_text(s)}"
                + (f"; of two chains the one {chains['ships']} the bus step: {chains['why']}" if chains.get('why') else '')
                + ". Review, then Apply Result to Board.")
            self._summary_value = self._final_summary(s)
            self._render_info()
        else:
            # Outright failure: say so plainly, with the child's last words.
            why = s.get('error') or ''
            tail = [ln for ln in self.other_lines if ln.strip()][-12:]
            if self.plan is None:
                why = why or "it stopped before it planned anything"
            self.set_status(f"Autorouter FAILED (exit code {self.returncode}) after "
                            f"{el}: {why or 'its last output is below the steps'}")
            self._summary_value = "Failed: no result to apply."
            self._detail_error = False
            self._detail_value = (
                f"The autorouter exited with code {self.returncode}.\n"
                + (f"{why}\n" if why else "")
                + "Command: " + " ".join(shlex.quote(a) for a in self.argv) + "\n"
                + "--- its last output ---\n" + "\n".join(tail))
            self._shown_row = None
            self._render_info()
        self.apply_btn.Enable(bool(ok))
        self.append_log(f"Autorouter finished (exit code {self.returncode}) in {el}\n")
        if self._plan_run:
            self._plan_run = False
            if ok and not self._stopped:
                self._apply_pending = True
                wx.CallAfter(self._plan_apply)

    def _plan_apply(self):
        try:
            if self.apply(confirm=False):
                from .gui_utils import mark_plan_step_produced
                mark_plan_step_produced(self)
        finally:
            self._apply_pending = False

    def _final_summary(self, s):
        """What ships and what Apply will bring back, before Apply."""
        res = s.get('output')
        counts = {}
        try:
            with open(res, encoding='utf-8', errors='replace') as fh:
                text = fh.read()
            import re
            # Board-level items: one indent step (a tab, or two spaces).
            counts = {k: len(re.findall(r'^(?:\t| {2})\(' + tok + r'\b', text, re.M))
                      for k, tok in (('tracks', 'segment'), ('arcs', 'arc'),
                                     ('vias', 'via'), ('zones', 'zone'))}
        except OSError:
            pass
        # (of the chain that ships: a run may have made two, autoroute.WithTheBuses)
        second = lambda tag: (tag or '').startswith('with_bus:')                             # noqa: E731
        moved = sum(int((r.get('summary') or {}).get('moved') or 0)
                    for r in self.rows
                    if r.get('tool') in ('decap', 'pose') and r.get('state') == 'done' and second(r.get('tag')) == second(s.get('final_tag')))
        open_nets = s.get('open_nets') or []
        lines = [f"Ships {s.get('final_step')} ({s.get('final_tag')}): "
                 f"{s.get('open')} open net(s)"
                 + (f" ({', '.join(open_nets[:8])}{' ...' if len(open_nets) > 8 else ''})"
                    if open_nets else "")
                 + f", {_drc_text(s)}" + (f"; {s['note']}" if s.get('note') else "")]
        try:
            from closing_grade import said
            from design_rules import held_words
            lines += [line[0].upper() + line[1:] + '.' for line in said(
                s['closing'], "routed to a fab's limits, not to the board's own stricter rules (\"Board's own rules\" keeps those)")]
            lines += [f"{net} is left open: no way was found within the board's rules ({held_words(rows)})."
                      for net, rows in (s.get('held_open') or {}).items()]
        except (ImportError, KeyError, TypeError):      # (the summary of an older run)
            pass
        # (nets that count as joined though KiCad links them, for no route can join them as the board is drawn)
        drawn = s.get('as_drawn') or {}
        lines += [line + '.' for line in drawn.get('said') or ()]
        unseen = [n for n in s.get('kicad_links') or () if n not in open_nets and n not in (drawn.get('nets') or ())]
        if unseen:
            lines.append(f"KiCad's own check finds unconnected what ours calls whole: {', '.join(unseen[:8])}.")
        for net, why in (s.get('no_way') or {}).items():
            lines.append(f"No order of routing closes {net}: {why}.")
        for net, why in (s.get('unjudged') or {}).items():
            lines.append(f"Whether {net} is joined could not be judged: no fill model of its pour on {why}, and no KiCad to ask.")
        if s.get('classes_apart'):           # (the net classes that ask more clearance than the rest: kept, or whose nets came nearer, how near and beside what)
            from autoroute import said_of_classes
            lines += [line[0].upper() + line[1:] + '.' for line in said_of_classes(s['classes_apart'], s.get('nearer_than_class'))]
        # (of a DDR memory: whether each byte runs on one layer with its strobe, and every net arrives in time)
        lines += (s.get('memory') or {}).get('said') or []
        if s.get('chains'):
            from autoroute import said_of_two
            lines += [line[0].upper() + line[1:] + '.' for line in said_of_two(s['chains'])]
        if s.get('failed'):
            from autoroute import said_of_failed
            lines.append(said_of_failed(s['failed']) + '.')
        if counts:
            lines.append(
                f"Apply makes the open board match it: {counts['tracks'] + counts['arcs']} "
                f"track(s), {counts['vias']} via(s), {counts['zones']} zone(s); the steps "
                f"that move parts moved {moved}. The confirmation lists every change.")
        return "\n".join(lines)

    # ------------------------------------------------------------- apply

    def _on_apply(self, event):
        self.apply()

    def apply(self, confirm=True):
        """Make the open board match the run's result (result_apply). CONFIRM:
        list the changes and ask first. Whether it applied (a result that
        changes nothing counts)."""
        def say(text, icon=wx.ICON_ERROR, title="Autorouter"):
            if confirm:
                wx.MessageBox(text, title, wx.OK | icon)
            else:
                self.set_status(text)
        s = self.summary or {}
        res = s.get('output')
        if not res or not os.path.isfile(res):
            return False
        try:
            import pcbnew
        except ImportError:
            say("Not running inside pcbnew.")
            return False
        board = pcbnew.GetBoard()
        if board is None:
            say("Board is no longer open.")
            return False
        from .result_apply import applied_copper, plan_apply, run_apply
        try:
            plan = plan_apply(board, res, pcbnew, fix_drc=bool(self.get_fix_drc()))
        except Exception as e:                                  # noqa: BLE001
            say(f"Could not read the result board: {e}")
            return False
        if not plan.has_changes:
            self.last_apply_message = "\n\n".join(plan.lines())
            say(self.last_apply_message, wx.ICON_INFORMATION, "Apply Autorouter Result")
            return True
        lines = plan.lines()
        lines.append("The open board is made to match the result board; it may "
                     "have changed since the run started, and this list is against "
                     "its state right now. Continue?")
        self.last_apply_message = "\n\n".join(lines)
        if confirm and wx.MessageBox(self.last_apply_message, "Apply Autorouter Result",
                                     wx.YES_NO | wx.ICON_WARNING) != wx.YES:
            return False
        stats = run_apply(board, plan, pcbnew)
        self.last_apply_stats = stats
        if self.sync_pcb_data_callback:
            self.sync_pcb_data_callback()
        if self.on_complete:
            self.on_complete()
        c = stats.get('copper') or {}
        z = stats.get('zones') or {}
        msg = (f"Applied: {stats['moved']} footprint pose(s), {applied_copper(c)}, "
               f"{z.get('added', 0)} zone(s) added and {z.get('removed', 0)} "
               f"removed. Use Edit -> Undo in pcbnew to revert.")
        self.set_status(msg)
        self.append_log("Autorouter apply: " + msg + "\n")
        return True

    # -------------------------------------------------------- close/destroy

    def _on_close(self, event):
        if self.is_running() and wx.MessageBox(
                "The autorouter is still running. Closing the dialog stops it.\n\n"
                "Close anyway?", "Autorouter",
                wx.YES_NO | wx.NO_DEFAULT | wx.ICON_WARNING) != wx.YES:
            return
        top = wx.GetTopLevelParent(self)
        if isinstance(top, wx.Dialog) and top.IsModal():
            top.EndModal(wx.ID_CANCEL)
        else:
            top.Close()

    def _on_destroy(self, event):
        if event.GetEventObject() is self:
            self.shutdown()
        event.Skip()

    def shutdown(self):
        """Stop the child before the dialog goes away."""
        try:
            self._timer.Stop()
        except Exception:                                       # noqa: BLE001
            pass
        from .child_run import stop_tree
        stop_tree(self._proc, grace=0)
