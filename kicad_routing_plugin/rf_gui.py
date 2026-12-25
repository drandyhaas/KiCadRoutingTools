"""RF routing tab: RF_<freq> net classes, rf_rules.toml, route_rf.py."""

import os
import sys
import tempfile
import threading
import time

import wx

PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(PLUGIN_DIR)
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)
_ENGINE_DIR = os.path.join(ROOT_DIR, 'py_router')
if os.path.isdir(_ENGINE_DIR) and _ENGINE_DIR not in sys.path:
    sys.path.insert(0, _ENGINE_DIR)

import routing_defaults as defaults
from rf_materials import MATERIAL_KEYS, describe, lookup, require
from rf_nets import (
    DEFAULT_HARMONIC, DEFAULT_IMPEDANCE, DEFAULT_LINE, DEFAULT_MAX_VIAS,
    DEFAULT_MATERIAL, DEFAULT_NET_PATTERN, SETTINGS_DEFAULTS, apply_toml,
    collect_non_rf_net_names, collect_rf_nets, format_freqs, format_hz,
    geometry_for_rules, lambda_for_class, load_rf_rules_file, rf_freq_classes,
    rf_rules_sidecar, save_rf_rules_toml,
)
from .gui_utils import (StdoutRedirector, mark_plan_step_produced,
                        ui_thread_status, wx_widget_alive)

LINE_LABELS = ('CPWG', 'microstrip', 'stripline')
LINE_VALUES = ('cpwg', 'microstrip', 'stripline')
#: route_rf.py --rf-variants default; CLI and GUI share the same number.
DEFAULT_RF_VARIANTS = 8



# Can / remaining controls are omitted in this PR (follow-up). Keep the
# route / apply / material path only.
_RF_TAB_INCLUDE_CANS = True
_RF_TAB_INCLUDE_REMAINING = False


def _omit_cans_remaining_ui(tab):
    """Hide and disable can / remaining widgets if present."""
    for name in (
        'auto_place_cans', 'sheet_can_membership', 'can_height',
        'suggest_cans_btn', 'place_cans_btn', 'autoroute_remaining_btn',
    ):
        w = getattr(tab, name, None)
        if w is None:
            continue
        try:
            w.Hide()
            w.Disable()
        except Exception:
            pass
    # Drop the sizer rows by hiding parent static boxes when possible.
    try:
        tab.Layout()
    except Exception:
        pass

class RfTab(wx.Panel):
    """Tab that drives py_router/route_rf.py on the open board."""

    def __init__(self, parent, pcb_data, board_filename,
                 get_shared_params=None, get_routing_config=None,
                 on_complete=None, append_log=None,
                 sync_pcb_data_callback=None):
        super().__init__(parent)
        self.pcb_data = pcb_data
        self.board_filename = board_filename
        self.get_shared_params = get_shared_params or (lambda: {})
        self.get_routing_config = get_routing_config
        self.on_complete = on_complete
        self.append_log = append_log
        self.sync_pcb_data_callback = sync_pcb_data_callback
        self._routing_thread = None
        self._cancel_requested = False
        self._poll_token = 0
        self._active_poll = None
        self._class_rows = {}
        self._suspend = False
        self._busy_tick = 0
        self._busy_started = None
        self._last_output_path = None
        self._ui_alive = True
        self._create_ui()
        if not _RF_TAB_INCLUDE_CANS or not _RF_TAB_INCLUDE_REMAINING:
            _omit_cans_remaining_ui(self)
        self.Bind(wx.EVT_WINDOW_DESTROY, self._on_destroy)
        self.reload_from_board()

    def _create_ui(self):
        main = wx.BoxSizer(wx.VERTICAL)

        table_box = wx.StaticBox(self, label="RF net classes")
        table_sizer = wx.StaticBoxSizer(table_box, wx.VERTICAL)
        hint = wx.StaticText(
            self, label="One row per RF_<freq> class. Width, CPWG gap and "
            "fence pitch are computed from the stackup.")
        hint.Wrap(720)
        table_sizer.Add(hint, 0, wx.ALL, 5)

        self.table_scroll = wx.ScrolledWindow(self, style=wx.VSCROLL | wx.TAB_TRAVERSAL)
        self.table_grid = wx.FlexGridSizer(cols=9, hgap=6, vgap=4)
        for col in (0, 1, 6, 7, 8):
            self.table_grid.AddGrowableCol(col, 1)
        self.table_scroll.SetSizer(self.table_grid)
        self.table_scroll.SetScrollRate(0, 10)
        self.table_scroll.SetMinSize((-1, 140))
        table_sizer.Add(self.table_scroll, 1, wx.EXPAND | wx.ALL, 5)

        self.error_text = wx.StaticText(self, label="")
        self.error_text.SetForegroundColour(wx.Colour(160, 0, 0))
        table_sizer.Add(self.error_text, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        main.Add(table_sizer, 1, wx.EXPAND | wx.ALL, 5)

        set_box = wx.StaticBox(self, label="Settings")
        set_sizer = wx.StaticBoxSizer(set_box, wx.VERTICAL)
        row = wx.BoxSizer(wx.HORIZONTAL)
        row.Add(wx.StaticText(self, label="Net pattern:"), 0,
                wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.net_pattern = wx.TextCtrl(self, value=DEFAULT_NET_PATTERN)
        self.net_pattern.SetToolTip(
            "Nets matching this pattern are RF nets (default RF_*).")
        self.net_pattern.Bind(wx.EVT_TEXT, self._on_settings_changed)
        row.Add(self.net_pattern, 1, wx.EXPAND)
        set_sizer.Add(row, 0, wx.EXPAND | wx.ALL, 5)

        mat_row = wx.BoxSizer(wx.HORIZONTAL)
        mat_row.Add(wx.StaticText(self, label="Material:"), 0,
                    wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.material = wx.Choice(self, choices=list(MATERIAL_KEYS))
        self.material.SetStringSelection(DEFAULT_MATERIAL)
        self.material.SetToolTip(
            "Laminate Dk/Df for RF width, gap and wavelength. "
            "board keeps the stackup as written. Thicknesses are not changed.")
        self.material.Bind(wx.EVT_CHOICE, self._on_settings_changed)
        mat_row.Add(self.material, 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 8)
        self.material_info = wx.StaticText(self, label="")
        mat_row.Add(self.material_info, 1, wx.ALIGN_CENTER_VERTICAL)
        set_sizer.Add(mat_row, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.thermal_bottom = wx.CheckBox(self, label="Thermal bottom layer")
        self.thermal_bottom.SetValue(False)
        self.thermal_bottom.SetToolTip(
            "Lowest copper layer of the stack is one solid GND plane. "
            "No RF tracks and no RF strip cuts on that layer.")
        self.thermal_bottom.Bind(wx.EVT_CHECKBOX, self._on_settings_changed)
        set_sizer.Add(self.thermal_bottom, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.rf_surrogate = wx.CheckBox(
            self, label="RF surrogate model (--rf-surrogate)")
        self.rf_surrogate.SetValue(False)
        self.rf_surrogate.SetToolTip(
            "Off (default): prior RF routing and can seating. On: load the "
            "published v22_comp model (89 features: RF copper geometry plus "
            "live footprint placement, rotation, and RF-path columns) and "
            "keep the best scored legal result. A model that cannot load "
            "is an error. Matches route_rf.py / suggest_rf_cans.py "
            "--rf-surrogate.")
        self.rf_surrogate.Bind(wx.EVT_CHECKBOX, self._on_rf_surrogate_changed)
        set_sizer.Add(self.rf_surrogate, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        var_row = wx.BoxSizer(wx.HORIZONTAL)
        var_row.Add(wx.StaticText(self, label="RF variants (--rf-variants):"), 0,
                    wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.rf_variants = wx.SpinCtrl(self, min=1, max=32)
        self.rf_variants.SetValue(DEFAULT_RF_VARIANTS)
        self.rf_variants.SetToolTip(
            "How many legal RF route variants to try when the surrogate is "
            "on (route_rf.py --rf-variants, default 8). Ignored when the "
            "surrogate is off.")
        self.rf_variants.Bind(wx.EVT_SPINCTRL, self._on_settings_changed)
        var_row.Add(self.rf_variants, 0, wx.ALIGN_CENTER_VERTICAL)
        set_sizer.Add(var_row, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.via_fence = wx.CheckBox(self, label="Via fence")
        self.via_fence.SetValue(True)
        self.via_fence.SetToolTip(
            "After RF routing, place rows of ground vias along each RF trace.")
        self.via_fence.Bind(wx.EVT_CHECKBOX, self._on_settings_changed)
        set_sizer.Add(self.via_fence, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.return_vias = wx.CheckBox(
            self, label="Ground return vias at layer changes")
        self.return_vias.SetValue(True)
        self.return_vias.SetToolTip(
            "At least two GND vias within one trace width of each RF via.")
        self.return_vias.Bind(wx.EVT_CHECKBOX, self._on_settings_changed)
        set_sizer.Add(self.return_vias, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.lock_first = wx.CheckBox(
            self, label="Route RF nets first and lock them")
        self.lock_first.SetValue(True)
        self.lock_first.SetToolTip(
            "Record routed RF nets as protected so later steps do not rip them.")
        self.lock_first.Bind(wx.EVT_CHECKBOX, self._on_settings_changed)
        set_sizer.Add(self.lock_first, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.auto_place_cans = wx.CheckBox(
            self, label="Autoplace RF components")
        self.auto_place_cans.SetValue(False)
        self.auto_place_cans.SetToolTip(
            "Off (default): Suggest RF cans only writes the design brief and "
            "no part is moved. On: Autoplace RF components seats footprints "
            "that are members of RF nets into each detected shield can. RF "
            "parts already inside a can are left alone. Locked footprints are "
            "never moved; a board with no shield can is left unplaced.")
        self.auto_place_cans.Bind(wx.EVT_CHECKBOX, self._on_auto_place_changed)
        set_sizer.Add(self.auto_place_cans, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.sheet_can_membership = wx.CheckBox(
            self, label="Use schematic pages for can membership")
        self.sheet_can_membership.SetValue(False)
        self.sheet_can_membership.SetToolTip(
            "Off (default): can members come from RF-stage nets only. On: the "
            "sibling KiCad export .net sheetpaths assign parts that share a "
            "schematic page with exactly one shield can into that can "
            "(including PA support parts the RF-net census misses). Requires "
            "a .net beside the board. Saved as sheet_can_membership in "
            "rf_rules.toml.")
        self.sheet_can_membership.Bind(
            wx.EVT_CHECKBOX, self._on_settings_changed)
        set_sizer.Add(
            self.sheet_can_membership, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        main.Add(set_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        res_box = wx.StaticBox(self, label="Results")
        res_sizer = wx.StaticBoxSizer(res_box, wx.VERTICAL)
        self.results_text = wx.TextCtrl(
            self, style=wx.TE_MULTILINE | wx.TE_READONLY | wx.HSCROLL, size=(-1, 120))
        self.results_text.SetFont(wx.Font(
            10, wx.FONTFAMILY_TELETYPE, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_NORMAL))
        res_sizer.Add(self.results_text, 1, wx.EXPAND | wx.ALL, 5)
        main.Add(res_sizer, 1, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        status_box = wx.StaticBox(self, label="Status")
        status_sizer = wx.StaticBoxSizer(status_box, wx.VERTICAL)
        self.status_text = wx.StaticText(self, label="Ready")
        status_sizer.Add(self.status_text, 0, wx.ALL, 5)
        self.progress_bar = wx.Gauge(self, range=100)
        status_sizer.Add(self.progress_bar, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        main.Add(status_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        can_row = wx.BoxSizer(wx.HORIZONTAL)
        can_row.Add(wx.StaticText(self, label="Can height (mm):"), 0,
                    wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 5)
        self.can_height = wx.SpinCtrlDouble(self, min=0.5, max=20, inc=0.1)
        self.can_height.SetDigits(2)
        self.can_height.SetValue(2.5)
        self.can_height.SetToolTip(
            "Room under the shield lid (datasheet). Required to suggest cans[].")
        can_row.Add(self.can_height, 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 8)
        self.suggest_cans_btn = wx.Button(self, label="Suggest RF cans")
        self.suggest_cans_btn.SetToolTip(
            "Write design-brief cans[]: RF parts in, others out of each shield can.")
        self.suggest_cans_btn.Bind(wx.EVT_BUTTON, self._on_suggest_cans)
        can_row.Add(self.suggest_cans_btn, 0, wx.RIGHT, 5)
        self.place_cans_btn = wx.Button(self, label="Autoplace RF components")
        self.place_cans_btn.SetToolTip(
            "Seat RF-net-member footprints into each detected shield can "
            "(enabled by the Autoplace RF components checkbox).")
        self.place_cans_btn.Bind(wx.EVT_BUTTON, self._on_place_cans)
        can_row.Add(self.place_cans_btn, 0)
        main.Add(can_row, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        self._refresh_place_enabled()
        self._refresh_rf_variants_enabled()

        post_box = wx.StaticBox(self, label="After RF place and copper")
        post_sizer = wx.StaticBoxSizer(post_box, wx.VERTICAL)
        post_hint = wx.StaticText(
            self,
            label="Route analogue, control, and power nets in pcbnew by hand, "
            "or autoroute them here. Nets matching the RF net pattern are "
            "excluded; RF copper marked protected is not ripped.")
        post_hint.Wrap(720)
        post_sizer.Add(post_hint, 0, wx.ALL, 5)
        self.autoroute_remaining_btn = wx.Button(
            self, label="Autoroute remaining nets")
        self.autoroute_remaining_btn.SetToolTip(
            "Run the same signal router as the Route tab on every net that "
            "does not match the RF net pattern.")
        self.autoroute_remaining_btn.Bind(
            wx.EVT_BUTTON, self._on_autoroute_remaining)
        post_sizer.Add(self.autoroute_remaining_btn, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)
        main.Add(post_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        btn = wx.BoxSizer(wx.HORIZONTAL)
        self.route_btn = wx.Button(self, label="Route RF nets")
        self.route_btn.SetToolTip("Route RF_* nets at the RF_<freq> class geometry")
        self.route_btn.Bind(wx.EVT_BUTTON, self._on_route)
        btn.Add(self.route_btn, 1, wx.RIGHT, 5)
        self.apply_btn = wx.Button(self, label="Apply RF copper to board")
        self.apply_btn.SetToolTip(
            "Copy the last RF route result (tracks and vias) onto the open "
            "board. Route RF nets also applies automatically when it finishes; "
            "use this to re-apply, or after a run that left a result file.")
        self.apply_btn.Bind(wx.EVT_BUTTON, self._on_apply_last)
        self.apply_btn.Disable()
        btn.Add(self.apply_btn, 1, wx.RIGHT, 5)
        self.cancel_btn = wx.Button(self, label="Close")
        self.cancel_btn.SetToolTip(
            "Close the dialog (running RF jobs are cancelled)")
        self.cancel_btn.Bind(wx.EVT_BUTTON, self._on_cancel_or_close)
        btn.Add(self.cancel_btn, 1)
        main.Add(btn, 0, wx.EXPAND | wx.LEFT | wx.RIGHT | wx.BOTTOM, 5)

        self.SetSizer(main)

    def _headers(self):
        labels = ("Net class", "Frequency", "Z0 (ohm)", "Line", "Harmonic",
                  "Max vias", "Width (mm)", "Gap (mm)", "Fence pitch (mm)")
        for lab in labels:
            t = wx.StaticText(self.table_scroll, label=lab)
            font = t.GetFont()
            font.MakeBold()
            t.SetFont(font)
            self.table_grid.Add(t, 0, wx.ALIGN_CENTER_VERTICAL)

    def _clear_table(self):
        self.table_grid.Clear(delete_windows=True)
        self._class_rows = {}

    def reload_from_board(self):
        """Rebuild the class table from the board and rf_rules.toml."""
        self._suspend = True
        try:
            path = self.board_filename
            sidecar = rf_rules_sidecar(path)
            classes, settings = {}, dict(SETTINGS_DEFAULTS)
            if sidecar:
                try:
                    classes, settings = load_rf_rules_file(
                        sidecar if os.path.isfile(sidecar) else None)
                except (OSError, ValueError, RuntimeError) as e:
                    self.error_text.SetLabel(str(e))
            self.net_pattern.SetValue(settings.get('net_pattern') or DEFAULT_NET_PATTERN)
            self.via_fence.SetValue(bool(settings.get('via_fence', True)))
            self.return_vias.SetValue(bool(settings.get('return_vias', True)))
            self.lock_first.SetValue(bool(settings.get('lock_first', True)))
            self.auto_place_cans.SetValue(
                bool(settings.get('auto_place_cans', False)))
            self.sheet_can_membership.SetValue(
                bool(settings.get('sheet_can_membership', False)))
            mat = settings.get('material') or DEFAULT_MATERIAL
            spec = lookup(mat) or require(DEFAULT_MATERIAL)
            self.material.SetStringSelection(spec.key)
            self._rebuild_class_table(classes)
            self._refresh_errors()
        finally:
            self._suspend = False
        self._refresh_place_enabled()
        self._refresh_rf_variants_enabled()
        self._update_geometry()

    def _rebuild_class_table(self, class_overrides):
        self._clear_table()
        self._headers()
        found = rf_freq_classes(self.board_filename)
        if not found:
            empty = wx.StaticText(self.table_scroll,
                                  label="No RF_<freq> net class on this board.")
            self.table_grid.Add(empty, 0, wx.ALIGN_CENTER_VERTICAL)
            for _ in range(8):
                self.table_grid.Add((0, 0))
        for name, hz, freqs in found:
            rec = class_overrides.get(name) or {}
            rules = apply_toml(name, hz, {name: rec}, frequencies_hz=freqs)
            name_t = wx.StaticText(self.table_scroll, label=name)
            freq_t = wx.StaticText(
                self.table_scroll, label=format_freqs(freqs) or format_hz(hz))
            z0 = wx.SpinCtrlDouble(self.table_scroll, min=1, max=200, inc=0.5)
            z0.SetDigits(1)
            z0.SetValue(rules.impedance)
            z0.Bind(wx.EVT_SPINCTRLDOUBLE, self._on_class_changed)
            line = wx.Choice(self.table_scroll, choices=list(LINE_LABELS))
            try:
                line.SetSelection(LINE_VALUES.index(rules.line))
            except ValueError:
                line.SetSelection(0)
            line.Bind(wx.EVT_CHOICE, self._on_class_changed)
            harm = wx.SpinCtrl(self.table_scroll, min=1, max=20)
            harm.SetValue(rules.harmonic)
            harm.Bind(wx.EVT_SPINCTRL, self._on_class_changed)
            mv = wx.SpinCtrl(self.table_scroll, min=0, max=20)
            mv.SetValue(rules.max_vias)
            mv.Bind(wx.EVT_SPINCTRL, self._on_class_changed)
            w_t = wx.StaticText(self.table_scroll, label="--")
            g_t = wx.StaticText(self.table_scroll, label="--")
            p_t = wx.StaticText(self.table_scroll, label="--")
            for w in (name_t, freq_t, z0, line, harm, mv, w_t, g_t, p_t):
                self.table_grid.Add(w, 0, wx.ALIGN_CENTER_VERTICAL)
            self._class_rows[name] = {
                'hz': hz, 'freqs': freqs, 'z0': z0, 'line': line,
                'harmonic': harm, 'max_vias': mv, 'width': w_t, 'gap': g_t,
                'pitch': p_t,
            }
        self.table_scroll.FitInside()
        self.table_scroll.Layout()

    def _class_overrides(self):
        out = {}
        for name, row in self._class_rows.items():
            sel = row['line'].GetSelection()
            line = LINE_VALUES[sel] if 0 <= sel < len(LINE_VALUES) else DEFAULT_LINE
            out[name] = {
                'impedance': float(row['z0'].GetValue()),
                'line': line,
                'harmonic': int(row['harmonic'].GetValue()),
                'max_vias': int(row['max_vias'].GetValue()),
            }
        return out

    def _material_key(self):
        sel = self.material.GetStringSelection()
        spec = lookup(sel)
        return spec.key if spec else DEFAULT_MATERIAL

    def get_config(self):
        """Settings plus per-class rows, for persistence / the plan executor."""
        cfg = {
            'net_pattern': self.net_pattern.GetValue().strip() or DEFAULT_NET_PATTERN,
            'via_fence': self.via_fence.GetValue(),
            'thermal_bottom': self.thermal_bottom.GetValue(),
            'rf_surrogate': self.rf_surrogate.GetValue(),
            'rf_variants': int(self.rf_variants.GetValue()),
            'return_vias': self.return_vias.GetValue(),
            'lock_first': self.lock_first.GetValue(),
            'auto_place_cans': self.auto_place_cans.GetValue(),
            'sheet_can_membership': self.sheet_can_membership.GetValue(),
            'material': self._material_key(),
            'classes': self._class_overrides(),
        }
        return cfg

    def set_config(self, cfg):
        if not isinstance(cfg, dict):
            return
        self._suspend = True
        try:
            if 'net_pattern' in cfg and cfg['net_pattern']:
                self.net_pattern.SetValue(str(cfg['net_pattern']))
            if 'via_fence' in cfg:
                self.via_fence.SetValue(bool(cfg['via_fence']))
            if 'thermal_bottom' in cfg:
                self.thermal_bottom.SetValue(bool(cfg['thermal_bottom']))
            if 'rf_surrogate' in cfg:
                self.rf_surrogate.SetValue(bool(cfg['rf_surrogate']))
            if 'rf_variants' in cfg:
                try:
                    self.rf_variants.SetValue(max(1, int(cfg['rf_variants'])))
                except (TypeError, ValueError):
                    self.rf_variants.SetValue(DEFAULT_RF_VARIANTS)
            if 'return_vias' in cfg:
                self.return_vias.SetValue(bool(cfg['return_vias']))
            if 'lock_first' in cfg:
                self.lock_first.SetValue(bool(cfg['lock_first']))
            if 'auto_place_cans' in cfg:
                self.auto_place_cans.SetValue(bool(cfg['auto_place_cans']))
            if 'sheet_can_membership' in cfg:
                self.sheet_can_membership.SetValue(
                    bool(cfg['sheet_can_membership']))
            if cfg.get('material'):
                spec = lookup(cfg['material'])
                if spec:
                    self.material.SetStringSelection(spec.key)
            classes = cfg.get('classes') if isinstance(cfg.get('classes'), dict) else {}
            if classes and self._class_rows:
                for name, rec in classes.items():
                    row = self._class_rows.get(name)
                    if not row or not isinstance(rec, dict):
                        continue
                    if 'impedance' in rec:
                        row['z0'].SetValue(float(rec['impedance']))
                    if rec.get('line') in LINE_VALUES:
                        row['line'].SetSelection(LINE_VALUES.index(rec['line']))
                    if 'harmonic' in rec:
                        row['harmonic'].SetValue(int(rec['harmonic']))
                    if 'max_vias' in rec:
                        row['max_vias'].SetValue(int(rec['max_vias']))
        finally:
            self._suspend = False
        self._refresh_place_enabled()
        self._refresh_rf_variants_enabled()
        self._update_geometry()
        self._refresh_errors()

    def reset_to_defaults(self):
        self._suspend = True
        try:
            self.net_pattern.SetValue(DEFAULT_NET_PATTERN)
            self.via_fence.SetValue(True)
            self.thermal_bottom.SetValue(False)
            self.rf_surrogate.SetValue(False)
            self.rf_variants.SetValue(DEFAULT_RF_VARIANTS)
            self.return_vias.SetValue(True)
            self.lock_first.SetValue(True)
            self.auto_place_cans.SetValue(False)
            self.sheet_can_membership.SetValue(False)
            self.material.SetStringSelection(DEFAULT_MATERIAL)
            for name, row in self._class_rows.items():
                row['z0'].SetValue(DEFAULT_IMPEDANCE)
                row['line'].SetSelection(LINE_VALUES.index(DEFAULT_LINE))
                row['harmonic'].SetValue(DEFAULT_HARMONIC)
                row['max_vias'].SetValue(DEFAULT_MAX_VIAS)
        finally:
            self._suspend = False
        self._refresh_place_enabled()
        self._refresh_rf_variants_enabled()
        self._update_geometry()

    def save_toml(self, pcb_path=None):
        path = rf_rules_sidecar(pcb_path or self.board_filename)
        if not path:
            return None
        save_rf_rules_toml(path, self._class_overrides(), self.get_config())
        return path

    def _on_class_changed(self, event):
        if self._suspend:
            return
        self._update_geometry()

    def _busy(self):
        t = self._routing_thread
        return t is not None and t.is_alive()

    def _refresh_place_enabled(self):
        """The Place button follows the Auto-place checkbox (default off)."""
        busy = self._busy()
        try:
            self.place_cans_btn.Enable(
                bool(self.auto_place_cans.GetValue()) and not busy)
            self.autoroute_remaining_btn.Enable(not busy)
        except Exception:
            pass

    def shutdown(self):
        """Stop background work and invalidate UI pollers (dialog close)."""
        self._ui_alive = False
        self._cancel_requested = True
        self._stop_polls()

    def _safe_ui_status(self, message):
        """Update status/progress without touching deleted wx controls.

        Uses ui_thread_status (may YieldFor). Never call this *before* a copper
        or pose merge — a re-entrant Close can delete TextCtrls mid-apply.
        """
        if not getattr(self, '_ui_alive', True) or not self:
            return
        try:
            st = getattr(self, 'status_text', None)
            pb = getattr(self, 'progress_bar', None)
            if wx_widget_alive(st):
                ui_thread_status(st, pb if wx_widget_alive(pb) else None, message)
        except Exception:
            pass

    def _safe_status_label(self, message):
        """Set the status line without YieldFor (safe around apply)."""
        if not getattr(self, '_ui_alive', True) or not self:
            return
        try:
            st = getattr(self, 'status_text', None)
            if wx_widget_alive(st):
                st.SetLabel(message)
        except Exception:
            pass

    def _safe_set_results(self, text):
        """Set the Results box when it still exists."""
        if not getattr(self, '_ui_alive', True) or not self:
            return
        try:
            box = getattr(self, 'results_text', None)
            if wx_widget_alive(box):
                box.SetValue(text if text is not None else "")
        except Exception:
            pass

    def _publish_board_snapshot(self, board_path, suffix):
        """Atomically publish BOARD_PATH beside the project; return dest or None."""
        if not board_path or not os.path.isfile(board_path):
            return None
        if not self.board_filename:
            return None
        try:
            from kicad_parser import read_board_text
            from route_summary import publish_text_file
            dest = os.path.splitext(self.board_filename)[0] + suffix
            publish_text_file(dest, read_board_text(board_path, quiet=True))
            return dest if os.path.isfile(dest) else None
        except Exception:
            return None

    def _publish_rf_snapshot(self, routed_path):
        """Keep the last good RF route board as ``*.rf-route.kicad_pcb``."""
        return self._publish_board_snapshot(routed_path, '.rf-route.kicad_pcb')

    def _publish_place_snapshot(self, placed_path):
        """Keep the last RF can-seat board as ``*.rf-place.kicad_pcb``."""
        return self._publish_board_snapshot(placed_path, '.rf-place.kicad_pcb')

    def _persist_live_board(self, board):
        """Save the live pcbnew board to the project ``.kicad_pcb``.

        Place/route apply used to update memory only; the file on disk stayed
        stale, so a reload or an external inspect looked like "nothing applied".
        """
        path = self.board_filename
        if not path or board is None:
            return False
        try:
            from .gui_utils import save_board_via_ui_thread
            return bool(save_board_via_ui_thread(path, board))
        except Exception:
            return False

    def request_cancel(self):
        """Cooperative cancel for a running RF-tab job."""
        self._cancel_requested = True
        self._safe_status_label("Cancelling...")

    def _on_destroy(self, event):
        if event.GetEventObject() is self:
            self.shutdown()
            self._ui_alive = False
        event.Skip()

    def _stop_polls(self):
        self._poll_token += 1

    def _schedule_poll(self, name, ms, callback):
        token = self._poll_token

        def _tick():
            if token != self._poll_token:
                return
            if not self:
                return
            callback(token)

        self._active_poll = name
        wx.CallLater(ms, _tick)

    def _on_auto_place_changed(self, event):
        self._refresh_place_enabled()
        if self._suspend:
            return
        if self.auto_place_cans.GetValue():
            self.status_text.SetLabel("Autoplace RF components: on")
        else:
            self.status_text.SetLabel(
                "Autoplace RF components: off (no part will be moved)")

    def _on_rf_surrogate_changed(self, event):
        self._refresh_rf_variants_enabled()
        if self._suspend:
            return
        if self.rf_surrogate.GetValue():
            self.status_text.SetLabel(
                "RF surrogate: on (v22_comp placement, rotation, RF path)")
        else:
            self.status_text.SetLabel("RF surrogate: off")
        self._on_settings_changed(event)

    def _refresh_rf_variants_enabled(self):
        try:
            on = bool(self.rf_surrogate.GetValue()) and not self._busy()
            self.rf_variants.Enable(on)
        except Exception:
            pass

    def _on_settings_changed(self, event):
        if self._suspend:
            return
        self._refresh_errors()
        self._update_geometry()

    def _refresh_errors(self):
        pcb = self.pcb_data
        path = self.board_filename
        if pcb is None:
            self.error_text.SetLabel("")
            return
        try:
            census = collect_rf_nets(
                pcb, path, net_pattern=self.net_pattern.GetValue().strip()
                or DEFAULT_NET_PATTERN, class_overrides=self._class_overrides())
        except Exception as e:
            self.error_text.SetLabel(str(e))
            return
        if census.errors:
            self.error_text.SetLabel("  ".join(census.errors))
            self.error_text.Wrap(720)
        else:
            self.error_text.SetLabel("")

    def _update_geometry(self):
        spec = lookup(self._material_key())
        if spec:
            self.material_info.SetLabel(describe(spec))
        pcb = self.pcb_data
        if pcb is None:
            return
        surface = (list(pcb.board_info.copper_layers or ['F.Cu']) or ['F.Cu'])[0]
        for name, row in self._class_rows.items():
            sel = row['line'].GetSelection()
            line = LINE_VALUES[sel] if 0 <= sel < len(LINE_VALUES) else DEFAULT_LINE
            rules = apply_toml(
                name, row['hz'], {name: {
                    'impedance': float(row['z0'].GetValue()),
                    'line': line,
                    'harmonic': int(row['harmonic'].GetValue()),
                    'max_vias': int(row['max_vias'].GetValue()),
                }},
                frequencies_hz=row.get('freqs'))
            try:
                geom = geometry_for_rules(pcb, rules, material=self._material_key())
            except Exception:
                geom = {}
            g = geom.get(surface) or (next(iter(geom.values())) if geom else None)
            if g and g.width_mm > 0:
                row['width'].SetLabel(f"{g.width_mm:.3f}")
                row['gap'].SetLabel(f"{g.gap_mm:.3f}")
                lam = lambda_for_class(pcb, rules, geom, surface)
                row['pitch'].SetLabel(f"{lam / 20:.2f}" if lam else "--")
            else:
                row['width'].SetLabel("--")
                row['gap'].SetLabel("--")
                row['pitch'].SetLabel("--")
        self.table_scroll.Layout()

    def _on_cancel_or_close(self, event):
        self.shutdown()
        top = self.GetTopLevelParent()
        if isinstance(top, wx.Dialog) and top.IsModal():
            top.EndModal(wx.ID_CANCEL)
        else:
            top.Close()

    def _update_place_progress(self, message, percent=None, *, force_paint=False):
        """Show place progress on the status line, gauge, and results log.

        Must run on the wx main thread (CallAfter for the worker path).

        Do NOT call ui_thread_status / YieldFor here for worker-driven
        updates: pumping the UI category from CallAfter while a place
        thread and CallLater pollers are live re-enters pcbnew and has
        crashed KiCad (same class of failure as Gauge.Pulse). The worker
        sleeps between progress posts so the main loop can paint naturally.
        force_paint=True is only for the post-thread apply phase on the
        main thread (blocking), via ui_thread_status.
        """
        if not getattr(self, '_ui_alive', True) or not self:
            return
        try:
            if percent is not None:
                self.progress_bar.SetRange(100)
                self.progress_bar.SetValue(max(0, min(100, int(percent))))
            elapsed = ""
            if self._busy_started is not None:
                elapsed = f" ({int(time.monotonic() - self._busy_started)}s)"
            label = f"{message}{elapsed}"
            if force_paint:
                ui_thread_status(self.status_text, self.progress_bar, label)
            else:
                self.status_text.SetLabel(label)
            try:
                prev = self.results_text.GetValue()
                self.results_text.AppendText(
                    ("\n" if prev else "") + message)
            except Exception:
                try:
                    prev = self.results_text.GetValue()
                    self.results_text.SetValue(
                        message if not prev else (prev + "\n" + message))
                except Exception:
                    pass
        except Exception:
            pass

    def _update_route_progress(self, current, total, step_name):
        if not getattr(self, '_ui_alive', True) or not self:
            return
        try:
            elapsed = ""
            if self._busy_started is not None:
                elapsed = f" ({int(time.monotonic() - self._busy_started)}s)"
            if total > 0:
                self.progress_bar.SetRange(100)
                self.progress_bar.SetValue(
                    max(0, min(100, int(100 * current / total))))
                label = f"{step_name} ({current}/{total}){elapsed}"
            else:
                label = f"{step_name or 'RF routing'}{elapsed}"
                self._set_busy_progress(step_name or "RF routing...")
            self.status_text.SetLabel(label)
            # The dialog bottom bar normally shows Routing-tab board-wide
            # Total/Selected counts — overwrite it while RF work runs so it
            # is not read as "routing 111 nets".
            try:
                top = self.GetTopLevelParent()
                bar = getattr(top, 'status_bar', None)
                if bar is not None:
                    bar.SetLabel(label)
            except Exception:
                pass
            try:
                msg = str(step_name or '')
                if msg and (
                        msg.startswith('RF net ')
                        or msg.startswith('RF: ')
                        or msg.startswith('RF class ')):
                    prev = self.results_text.GetValue()
                    self.results_text.AppendText(
                        ("\n" if prev else "") + msg)
            except Exception:
                pass
        except Exception:
            pass

    def _quiet(self):
        return bool(getattr(self.GetTopLevelParent(),
                            '_suppress_completion_popups', False))

    def _safe_message(self, text, title, style=wx.OK | wx.ICON_INFORMATION):
        if self._quiet():
            return
        try:
            wx.MessageBox(text, title, style)
        except Exception:
            pass

    def _on_suggest_cans(self, event):
        if not _RF_TAB_INCLUDE_CANS:
            return
        if not self.board_filename or self.pcb_data is None:
            self._safe_message("No board file path; save the board first.",
                               "RF cans", wx.OK | wx.ICON_WARNING)
            return
        try:
            from rf_cans import suggest_cans, write_brief_cans
            height = float(self.can_height.GetValue())
            sug = suggest_cans(
                self.pcb_data, interior_height_mm=height,
                source="RF tab: can height control",
                net_pattern=self.net_pattern.GetValue().strip()
                or DEFAULT_NET_PATTERN,
                pcb_path=self.board_filename,
                sheet_can_membership=bool(
                    self.sheet_can_membership.GetValue()))
            if not sug.cans:
                msg = "\n".join(sug.notes) or "No shield can found."
                self.results_text.SetValue(msg)
                self.status_text.SetLabel("No RF cans suggested")
                self._safe_message(msg, "RF cans", wx.OK | wx.ICON_WARNING)
                return
            path = write_brief_cans(self.board_filename, sug.cans)
            report = [f"Wrote {path}", ""] + list(sug.notes)
            report.append(f"RF parts: {sug.rf_refs}")
            self.results_text.SetValue("\n".join(report))
            self.status_text.SetLabel(
                f"Suggested {len(sug.cans)} can(s) into design brief")
        except Exception as e:
            self.status_text.SetLabel(f"Suggest cans failed: {e}")
            self.results_text.SetValue(str(e))
            self._safe_message(str(e), "RF cans", wx.OK | wx.ICON_ERROR)

    def _on_place_cans(self, event):
        if not _RF_TAB_INCLUDE_CANS:
            return
        if not self.auto_place_cans.GetValue():
            self.status_text.SetLabel(
                "Autoplace RF components is off: tick it to place parts")
            self._refresh_place_enabled()
            return
        if not self.board_filename:
            self._safe_message("No board file path; save the board first.",
                               "RF cans", wx.OK | wx.ICON_WARNING)
            return
        self._stop_polls()
        self._set_action_buttons_enabled(False)
        self._cancel_requested = False
        self._busy_tick = 0
        self._busy_started = time.monotonic()
        self._set_busy_progress("Autoplacing RF components in shield cans...")
        self.results_text.SetValue("")
        height = float(self.can_height.GetValue())
        pattern = self.net_pattern.GetValue().strip() or DEFAULT_NET_PATTERN
        sheet_mode = bool(self.sheet_can_membership.GetValue())
        rf_surrogate = bool(self.rf_surrogate.GetValue())
        self._routing_thread = threading.Thread(
            target=self._run_place_cans,
            args=(height, pattern, sheet_mode, rf_surrogate), daemon=True)
        self._routing_thread.start()
        self._schedule_poll('place_cans', 200, self._poll_place_cans)

    def _run_place_cans(self, height, pattern, sheet_mode=False,
                        rf_surrogate=False):
        workdir = None
        try:
            from .child_run import snapshot_board
            from rf_cans import seat_rf_cans
            workdir = tempfile.mkdtemp(prefix='krt_rf_cans_')
            staged = snapshot_board(workdir, self.board_filename)
            out = os.path.join(workdir, 'cans_out.kicad_pcb')

            def on_progress(message, percent=None):
                if self._cancel_requested or not getattr(self, '_ui_alive', True):
                    return
                # Queue UI work then release the GIL long enough for the
                # main loop to paint — no YieldFor from the progress path.
                wx.CallAfter(self._update_place_progress, message, percent)
                time.sleep(0.05)

            summary = seat_rf_cans(
                staged, out,
                interior_height_mm=height,
                source="RF tab: can height control",
                net_pattern=pattern,
                write_brief=True,
                brief_path=None,
                progress=on_progress,
                # Staged temp has no sibling .net; use the project board.
                netlist_pcb_path=self.board_filename,
                sheet_can_membership=bool(sheet_mode),
                rf_surrogate=bool(rf_surrogate),
            )
            # Also merge into the live board's brief beside the real path.
            if summary.get('cans'):
                from rf_cans import write_brief_cans
                write_brief_cans(self.board_filename, summary['cans'])
            self._routing_result = {
                'kind': 'place_cans', 'summary': summary,
                'output': out if summary.get('output') else None,
                'workdir': workdir,
            }
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._routing_result = {
                'kind': 'place_cans', 'error': str(e), 'workdir': workdir}

    def _poll_place_cans(self, token):
        if token != self._poll_token:
            return
        if self._busy():
            self._schedule_poll('place_cans', 200, self._poll_place_cans)
            return
        try:
            if token == self._poll_token:
                self._on_place_cans_complete()
        finally:
            if token == self._poll_token:
                self._finish_action_buttons()

    def _set_action_buttons_enabled(self, enabled):
        for btn in (self.route_btn, self.suggest_cans_btn, self.place_cans_btn,
                    self.autoroute_remaining_btn):
            try:
                (btn.Enable if enabled else btn.Disable)()
            except Exception:
                pass
        if not enabled:
            try:
                self.apply_btn.Disable()
            except Exception:
                pass
        self._refresh_rf_variants_enabled()

    def _finish_action_buttons(self):
        if not self:
            return
        try:
            if wx_widget_alive(getattr(self, 'route_btn', None)):
                self.route_btn.Enable()
            if (self._last_output_path and os.path.isfile(self._last_output_path)
                    and wx_widget_alive(getattr(self, 'apply_btn', None))):
                self.apply_btn.Enable()
            if wx_widget_alive(getattr(self, 'suggest_cans_btn', None)):
                self.suggest_cans_btn.Enable()
        except Exception:
            pass
        self._refresh_place_enabled()
        self._refresh_rf_variants_enabled()
        self._busy_started = None
        try:
            if wx_widget_alive(getattr(self, 'progress_bar', None)):
                self.progress_bar.SetValue(0)
        except Exception:
            pass

    def _on_place_cans_complete(self):
        if not self:
            return
        result = getattr(self, '_routing_result', None) or {}
        try:
            if wx_widget_alive(getattr(self, 'progress_bar', None)):
                self.progress_bar.SetValue(
                    100 if not self._cancel_requested else 0)
        except Exception:
            pass
        if self._cancel_requested:
            self._safe_status_label("RF can placement: cancelled")
            return
        if result.get('error'):
            self._safe_status_label(f"Place cans failed: {result['error']}")
            self._safe_set_results(result['error'])
            self._safe_message(result['error'], "RF cans", wx.OK | wx.ICON_ERROR)
            return
        summary = result.get('summary') or {}
        out = result.get('output')
        # Pose merge first — must not depend on Results/status TextCtrls.
        moved = 0
        if out and os.path.isfile(out):
            try:
                moved, _ = self._apply_placement(out)
                skipped = getattr(self, '_apply_locked_skipped', [])
                label = f"RF can placement applied ({moved} parts moved)"
                if skipped:
                    label += f"; locked, not moved: {', '.join(sorted(skipped))}"
                self._safe_status_label(label)
                try:
                    if self.sync_pcb_data_callback:
                        self.sync_pcb_data_callback()
                except Exception:
                    pass
            except Exception as e:
                self._safe_status_label(f"Apply placement failed: {e}")
                self._safe_set_results(str(e))
                self._safe_message(str(e), "RF cans", wx.OK | wx.ICON_ERROR)
                return
        else:
            self._safe_status_label(
                f"Suggested {len(summary.get('cans') or [])} can(s); "
                f"no poses to apply")
        lines = list(summary.get('notes') or [])
        lines.append(f"placements: {len(summary.get('placements') or [])}")
        if summary.get('brief'):
            lines.append(f"brief: {self.board_filename} (.design-brief.json)")
        try:
            prior = ""
            if wx_widget_alive(getattr(self, 'results_text', None)):
                prior = (self.results_text.GetValue() or '').strip()
        except Exception:
            prior = ''
        block = "\n".join(lines)
        self._safe_set_results(
            (prior + "\n\n" + block) if prior else block)
        try:
            if wx_widget_alive(getattr(self, 'results_text', None)):
                self.results_text.ShowPosition(
                    self.results_text.GetLastPosition())
        except Exception:
            pass

    def _apply_placement(self, output_path):
        """Apply footprint poses from a placed board onto the open pcbnew board.

        Publishes ``*.rf-place.kicad_pcb`` and saves the project board file.
        Pose merge itself does not require live TextCtrls.
        """
        import pcbnew
        from kicad_parser import parse_kicad_pcb
        from .result_apply import apply_pose, pose_moves
        board = pcbnew.GetBoard()
        if board is None:
            raise RuntimeError("Board is no longer open")
        self._publish_place_snapshot(output_path)
        self._safe_status_label("Applying RF component poses to the board...")
        result_pcb = parse_kicad_pcb(output_path)
        moves, _outline_skipped, _unreachable = pose_moves(
            board, result_pcb, pcbnew)
        moved = 0
        self._apply_locked_skipped = []
        total = len(moves)
        last_paint = 0.0
        for i, (ref, fp, parsed) in enumerate(moves, 1):
            if fp.IsLocked():
                # Defense in depth: the engine never proposes a locked part,
                # but the live board is the authority on the lock.
                self._apply_locked_skipped.append(ref)
                continue
            pct = int(100 * i / total) if total else 100
            now = time.monotonic()
            # Throttle YieldFor paints — every pose would re-enter too hard.
            paint = (i == total) or (now - last_paint >= 0.08)
            if paint:
                last_paint = now
            # Progress is best-effort; never skip apply_pose for a dead TextCtrl.
            try:
                self._update_place_progress(
                    f"applying pose {i} out of {total}: {ref}", pct,
                    force_paint=paint)
            except Exception:
                pass
            apply_pose(fp, parsed, pcbnew)
            moved += 1
        try:
            board.BuildConnectivity()
        except Exception:
            pass
        try:
            pcbnew.Refresh()
        except Exception:
            pass
        self._persist_live_board(board)
        return moved, 0

    def _set_busy_progress(self, label):
        """Advance the gauge without wx.Gauge.Pulse() (Pulse can SIGSEGV pcbnew)."""
        self._busy_tick = (self._busy_tick + 3) % 95
        try:
            self.progress_bar.SetRange(100)
            self.progress_bar.SetValue(5 + self._busy_tick)
        except Exception:
            pass
        elapsed = ""
        if self._busy_started is not None:
            elapsed = f" ({int(time.monotonic() - self._busy_started)}s)"
        try:
            self.status_text.SetLabel(f"{label}{elapsed}")
        except Exception:
            pass

    def _on_route(self, event):
        if not self.board_filename:
            self._safe_message("No board file path; save the board first.",
                               "RF routing", wx.OK | wx.ICON_WARNING)
            return
        self.save_toml()
        self._stop_polls()
        self._set_action_buttons_enabled(False)
        self.cancel_btn.SetLabel("Cancel")
        self._cancel_requested = False
        self._busy_tick = 0
        self._busy_started = time.monotonic()
        # Do NOT call progress_bar.Pulse(): indeterminate gauge animation
        # schedules timers that can re-enter the plugin and SIGSEGV pcbnew
        # (see gui_utils.ui_thread_status). Step SetValue from the poll instead.
        self._set_busy_progress("Routing RF nets...")
        try:
            top = self.GetTopLevelParent()
            bar = getattr(top, 'status_bar', None)
            if bar is not None:
                bar.SetLabel("RF routing: starting (RF_* nets only)...")
        except Exception:
            pass
        self.results_text.SetValue("RF routing started (RF_* nets only)\n")
        shared = self.get_shared_params() if self.get_shared_params else {}
        cfg = self.get_config()
        self._routing_thread = threading.Thread(
            target=self._run_rf, args=(cfg, shared), daemon=True)
        self._routing_thread.start()
        self._schedule_poll('route_rf', 200, self._poll)

    def _run_rf(self, cfg, shared):
        original_stdout = sys.stdout
        if self.append_log:
            sys.stdout = StdoutRedirector(self.append_log, original_stdout)
        workdir = None
        try:
            from .child_run import snapshot_board
            workdir = tempfile.mkdtemp(prefix='krt_rf_')
            staged = snapshot_board(workdir, self.board_filename)
            self.save_toml(staged)
            from route_rf import batch_route_rf
            out = os.path.join(workdir, 'rf_out.kicad_pcb')

            def check_cancel():
                return self._cancel_requested

            def on_progress(current, total, net_name=""):
                if self._cancel_requested:
                    return
                wx.CallAfter(self._update_route_progress, current, total,
                             net_name or "RF routing")

            summary = batch_route_rf(
                staged, out,
                grid_step=shared.get('grid_step', defaults.GRID_STEP),
                via_size=shared.get('via_size'),
                via_drill=shared.get('via_drill'),
                clearance=shared.get('clearance'),
                verbose=bool(shared.get('verbose')),
                net_pattern=cfg['net_pattern'],
                via_fence=cfg['via_fence'],
                return_vias=cfg['return_vias'],
                lock_first=cfg['lock_first'],
                thermal_bottom=bool(cfg.get('thermal_bottom')),
                rf_surrogate=bool(cfg.get('rf_surrogate')),
                rf_variants=int(cfg.get('rf_variants') or DEFAULT_RF_VARIANTS),
                class_overrides=cfg.get('classes'),
                material=cfg.get('material'),
                progress_callback=on_progress,
                cancel_check=check_cancel,
            )
            self._routing_result = {
                'summary': summary, 'output': out, 'workdir': workdir,
                'cancel': check_cancel(),
            }
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._routing_result = {'error': str(e), 'workdir': workdir}
        finally:
            sys.stdout = original_stdout

    def _poll(self, token):
        if token != self._poll_token:
            return
        if self._busy():
            if self._cancel_requested:
                self._set_busy_progress("Cancelling...")
            # Do not overwrite per-net RF progress with a generic label —
            # progress_callback already drives status_text / the dialog bar.
            elif self._busy_started is not None:
                try:
                    cur = self.status_text.GetLabel()
                except Exception:
                    cur = ""
                if cur.startswith("RF ") or cur.startswith("RF:") or "RF net" in cur:
                    # Keep the last RF progress line; only refresh elapsed.
                    base = cur.rsplit(" (", 1)[0]
                    self.status_text.SetLabel(
                        f"{base} ({int(time.monotonic() - self._busy_started)}s)")
                elif not cur or cur.startswith("Routing RF"):
                    self._set_busy_progress("Routing RF nets...")
            self._schedule_poll('route_rf', 200, self._poll)
            return
        try:
            if token == self._poll_token:
                from .gui_utils import redirect_prints_to_log
                with redirect_prints_to_log(self.append_log):
                    self._on_complete_body()
        finally:
            if token == self._poll_token:
                self._finish_action_buttons()
                try:
                    if wx_widget_alive(getattr(self, 'cancel_btn', None)):
                        self.cancel_btn.SetLabel("Close")
                except Exception:
                    pass

    def _on_autoroute_remaining(self, event):
        if not _RF_TAB_INCLUDE_REMAINING:
            return
        if not self.board_filename or self.pcb_data is None:
            self._safe_message("No board file path; save the board first.",
                               "RF routing", wx.OK | wx.ICON_WARNING)
            return
        if self.sync_pcb_data_callback:
            try:
                self.sync_pcb_data_callback()
            except Exception:
                pass
        pattern = self.net_pattern.GetValue().strip() or DEFAULT_NET_PATTERN
        net_names = collect_non_rf_net_names(self.pcb_data, pattern)
        if not net_names:
            self.status_text.SetLabel(
                "No non-RF nets to autoroute (check the net pattern)")
            return
        self.save_toml()
        self._stop_polls()
        self._set_action_buttons_enabled(False)
        self.cancel_btn.SetLabel("Cancel")
        self._cancel_requested = False
        self._busy_tick = 0
        self._busy_started = time.monotonic()
        self._set_busy_progress(
            f"Autorouting {len(net_names)} remaining net(s)...")
        self.results_text.SetValue(
            "Nets: " + ", ".join(net_names[:40])
            + (" ..." if len(net_names) > 40 else ""))
        self._routing_thread = threading.Thread(
            target=self._run_autoroute_remaining,
            args=(pattern, net_names), daemon=True)
        self._routing_thread.start()
        self._schedule_poll('autoroute_remaining', 200, self._poll_autoroute)

    def _routing_config_or_defaults(self, net_names):
        if self.get_routing_config:
            try:
                cfg = dict(self.get_routing_config())
                cfg['nets'] = net_names
                return cfg
            except Exception:
                pass
        shared = self.get_shared_params() if self.get_shared_params else {}
        return {
            'nets': net_names,
            'layers': defaults.DEFAULT_LAYERS,
            'clearance': shared.get('clearance', defaults.CLEARANCE),
            'via_size': shared.get('via_size', defaults.VIA_SIZE),
            'via_drill': shared.get('via_drill', defaults.VIA_DRILL),
            'grid_step': shared.get('grid_step', defaults.GRID_STEP),
            'verbose': shared.get('verbose', False),
            'track_width': defaults.TRACK_WIDTH,
            'track_width_from_class': True,
            'via_from_class': True,
            'fix_drc_settings': True,
        }

    def _run_autoroute_remaining(self, pattern, net_names):
        original_stdout = sys.stdout
        if self.append_log:
            sys.stdout = StdoutRedirector(self.append_log, original_stdout)
        workdir = None
        try:
            import clearance_ledger
            clearance_ledger.reset()
            from fab_tiers import set_fab_tier_from_config
            from rf_remaining import batch_route_remaining

            config = self._routing_config_or_defaults(net_names)
            set_fab_tier_from_config(config)
            workdir = tempfile.mkdtemp(prefix='krt_rf_remain_')
            from .child_run import snapshot_board
            staged = snapshot_board(workdir, self.board_filename)
            out = os.path.join(workdir, 'remain_out.kicad_pcb')

            def check_cancel():
                return self._cancel_requested

            def on_progress(current, total, net_name=""):
                wx.CallAfter(self._update_route_progress, current, total,
                             net_name or "Routing")
                time.sleep(0.01)

            summary = batch_route_remaining(
                staged, out,
                net_pattern=pattern,
                net_names=net_names,
                routing=config,
                progress_callback=on_progress,
                cancel_check=check_cancel,
                pcb_data=self.pcb_data,
            )
            self._routing_result = {
                'kind': 'autoroute_remaining',
                'summary': summary,
                'output': summary.get('output'),
                'workdir': workdir,
            }
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._routing_result = {
                'kind': 'autoroute_remaining', 'error': str(e),
                'workdir': workdir}
        finally:
            sys.stdout = original_stdout

    def _poll_autoroute(self, token):
        if token != self._poll_token:
            return
        if self._busy():
            if self._cancel_requested:
                self._set_busy_progress("Cancelling...")
            self._schedule_poll('autoroute_remaining', 200, self._poll_autoroute)
            return
        try:
            if token == self._poll_token:
                self._on_autoroute_complete()
        finally:
            if token == self._poll_token:
                self._finish_action_buttons()
                try:
                    if wx_widget_alive(getattr(self, 'cancel_btn', None)):
                        self.cancel_btn.SetLabel("Close")
                except Exception:
                    pass

    def _on_autoroute_complete(self):
        if not self:
            return
        result = getattr(self, '_routing_result', None) or {}
        try:
            if wx_widget_alive(getattr(self, 'progress_bar', None)):
                self.progress_bar.SetValue(
                    100 if not self._cancel_requested else 0)
        except Exception:
            pass
        if self._cancel_requested:
            self._safe_status_label("Autoroute remaining nets: cancelled")
            return
        if result.get('error'):
            self._safe_status_label(f"Autoroute failed: {result['error']}")
            self._safe_set_results(result['error'])
            self._safe_message(result['error'], "RF routing",
                               wx.OK | wx.ICON_ERROR)
            return
        out = result.get('output')
        summary = result.get('summary') or {}
        if out and os.path.isfile(out):
            try:
                tracks, vias = self._apply_output(out)
            except Exception as e:
                self._safe_status_label(f"Apply copper failed: {e}")
                self._safe_message(str(e), "RF routing", wx.OK | wx.ICON_ERROR)
                return
            ok = summary.get('successful', 0)
            bad = summary.get('failed') or []
            self._safe_status_label(
                f"Autorouted remaining nets ({tracks} tracks, {vias} vias; "
                f"{ok} ok, {len(bad)} failed)")
            try:
                if self.sync_pcb_data_callback:
                    self.sync_pcb_data_callback()
            except Exception:
                pass
            mark_plan_step_produced(self)
            try:
                if self.on_complete:
                    self.on_complete([])
            except Exception:
                pass
        else:
            self._safe_status_label("Autoroute remaining nets finished")

    def _format_report(self, summary):
        lines = []
        if summary.get('errors'):
            lines.append("Errors:")
            for e in summary['errors']:
                lines.append(f"  {e}")
        geom = summary.get('geometry') or {}
        for cname, layers in geom.items():
            lines.append(f"{cname}:")
            for layer, g in layers.items():
                lines.append(
                    f"  {layer}: width {g.get('width_mm')} mm  "
                    f"gap {g.get('gap_mm')} mm  line {g.get('line')}")
        nets = summary.get('rf_nets') or []
        if nets:
            lines.append("Nets: " + ", ".join(nets))
        if summary.get('return_vias') or summary.get('fenced_vias'):
            lines.append(
                f"Return vias: {summary.get('return_vias', 0)}  "
                f"Fence vias: {summary.get('fenced_vias', 0)}")
        fails = summary.get('failures') or []
        if fails:
            lines.append("Could not meet RF rules:")
            for row in fails:
                lines.append(f"  {row.get('net')}:")
                for r in row.get('reasons') or []:
                    lines.append(f"    - {r}")
        elif summary.get('ok'):
            lines.append("RF rules met.")
        sur = summary.get('rf_surrogate')
        if isinstance(sur, dict):
            variant = sur.get('variant')
            if variant is not None:
                lines.append(
                    f"RF surrogate: kept variant {int(variant) + 1}; "
                    f"candidates {sur.get('candidates', '?')}; "
                    f"model changed the choice {sur.get('changed', '?')} time(s)")
            else:
                lines.append("RF surrogate scores are in the log.")
        return "\n".join(lines) + "\n"

    def _on_complete_body(self):
        """Finish Route RF nets: apply copper first, then update UI.

        Copper merge must not depend on Results/status TextCtrls surviving.
        """
        try:
            if wx_widget_alive(getattr(self, 'progress_bar', None)):
                self.progress_bar.SetValue(100)
        except Exception:
            pass
        result = getattr(self, '_routing_result', None)
        if self._cancel_requested:
            self._cancel_requested = False
            self._safe_status_label("Cancelled")
            return
        if not result:
            self._safe_status_label("Finished (no result)")
            return
        if 'error' in result:
            self._safe_status_label(f"Failed: {result['error']}")
            self._safe_set_results(result['error'])
            self._safe_message(result['error'], "RF routing",
                               wx.OK | wx.ICON_ERROR)
            return
        summary = result.get('summary') or {}
        report = self._format_report(summary)
        if summary.get('errors') and not summary.get('rf_nets'):
            self._safe_set_results(report)
            self._safe_status_label("RF net class incomplete")
            return
        out = result.get('output')
        applied = False
        tracks = vias = 0
        if out and os.path.isfile(out) and not summary.get('errors'):
            # Apply BEFORE Results/status TextCtrl updates.
            try:
                tracks, vias = self._apply_output(out)
                applied = True
                mark_plan_step_produced(self)
            except Exception as e:
                self._safe_status_label(f"Apply RF copper failed: {e}")
                self._safe_set_results(str(e))
                self._safe_message(str(e), "RF routing",
                                   wx.OK | wx.ICON_ERROR)
                return
        elif out and os.path.isfile(out):
            # Soft errors: still publish so Apply RF copper can retry.
            durable = self._publish_rf_snapshot(out)
            self._last_output_path = durable or out

        self._safe_set_results(report)
        try:
            if (self._last_output_path
                    and os.path.isfile(self._last_output_path)
                    and wx_widget_alive(getattr(self, 'apply_btn', None))):
                self.apply_btn.Enable()
        except Exception:
            pass

        if applied:
            fails = summary.get('failures') or []
            if fails:
                self._safe_status_label(
                    f"RF routing applied ({tracks} tracks, {vias} vias); "
                    f"{len(fails)} net(s) failed RF rules and were left unrouted")
            else:
                self._safe_status_label(
                    f"RF routing complete ({tracks} tracks, {vias} vias added)")
            try:
                if self.sync_pcb_data_callback:
                    self.sync_pcb_data_callback()
            except Exception:
                pass
            try:
                if self.on_complete:
                    self.on_complete(summary.get('rf_nets') or [])
            except Exception:
                pass
            if fails:
                self._safe_message(report, "RF rules not met",
                                   wx.OK | wx.ICON_WARNING)
        else:
            self._safe_status_label("RF routing finished with errors")
            mark_plan_step_produced(self)
            try:
                if self.on_complete:
                    self.on_complete(summary.get('rf_nets') or [])
            except Exception:
                pass

    def _on_apply_last(self, event):
        out = self._last_output_path
        if not out or not os.path.isfile(out):
            # Fall back to the durable sidecar beside the project.
            if self.board_filename:
                side = (os.path.splitext(self.board_filename)[0]
                        + '.rf-route.kicad_pcb')
                if os.path.isfile(side):
                    out = side
                    self._last_output_path = side
        if not out or not os.path.isfile(out):
            self._safe_message(
                "No RF route result to apply. Run Route RF nets first.",
                "RF routing", wx.OK | wx.ICON_WARNING)
            return
        try:
            tracks, vias = self._apply_output(out)
            self._safe_status_label(
                f"Applied RF copper ({tracks} tracks, {vias} vias)")
            try:
                if self.sync_pcb_data_callback:
                    self.sync_pcb_data_callback()
            except Exception:
                pass
        except Exception as e:
            self._safe_status_label(f"Apply failed: {e}")
            self._safe_message(str(e), "RF routing", wx.OK | wx.ICON_ERROR)

    def _apply_output(self, output_path):
        """Merge RF copper onto the live board and save the project file.

        Publishes ``*.rf-route.kicad_pcb`` first. Copper merge does not call
        ui_thread_status / YieldFor and does not require live TextCtrls.
        """
        import pcbnew
        from kicad_parser import parse_kicad_pcb
        from .result_apply import apply_copper
        board = pcbnew.GetBoard()
        if board is None:
            self._safe_message("Board is no longer open", "Error",
                               wx.OK | wx.ICON_ERROR)
            return 0, 0
        durable = self._publish_rf_snapshot(output_path)
        if durable:
            self._last_output_path = durable
        else:
            self._last_output_path = output_path
        # Status label only (no YieldFor) — keep Close from re-entering mid-merge.
        self._safe_status_label("Applying RF copper to the board...")
        result_pcb = parse_kicad_pcb(output_path)
        c = apply_copper(board, result_pcb, pcbnew)
        try:
            board.BuildConnectivity()
        except Exception:
            pass
        try:
            pcbnew.Refresh()
        except Exception:
            pass
        self._persist_live_board(board)
        return c.get('tracks_added', 0), c.get('vias_added', 0)
