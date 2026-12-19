#!/usr/bin/env python3
"""RF tab: route/place complete applies without live TextCtrls; persists board.

  python3 tests/test_rf_gui_apply.py

1. Route complete calls copper apply even when Results/status TextCtrls are dead.
2. Apply RF copper does not require a live TextCtrl.
3. Place complete calls pose apply even when Results/status TextCtrls are dead.
4. Successful apply publishes durable sidecars and asks to persist the board file.
"""
from __future__ import annotations

import os
import sys
import tempfile
import types

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))


def _stub_wx():
    wx = types.ModuleType('wx')

    class _Any:
        def __init__(self, *a, **k):
            pass

        def __or__(self, other):
            return self

        __ror__ = __or__

    def _getattr(name):
        if name.isupper():
            return _Any()
        return type(name, (_Any,), {})

    wx.__dict__['__getattr__'] = _getattr
    wx.Panel = type('Panel', (), {'__init__': lambda self, *a, **k: None})
    wx.CallAfter = lambda f, *a, **k: f(*a, **k)
    wx.CallLater = lambda ms, f, *a, **k: None
    wx.OK = 1
    wx.ICON_ERROR = 2
    wx.ICON_WARNING = 4
    wx.ICON_INFORMATION = 8
    wx.MessageBox = lambda *a, **k: None
    sys.modules['wx'] = wx
    return wx


_stub_wx()

from kicad_routing_plugin import rf_gui  # noqa: E402

# rf_gui imported wx_widget_alive by name — patch the tab module's binding.
rf_gui.wx_widget_alive = lambda widget: False  # pretend all TextCtrls dead

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class _DeadCtrl:
    """wx control whose C++ side is gone (wx_widget_alive -> False)."""

    def SetLabel(self, *a, **k):
        raise RuntimeError("wrapped C/C++ object of type wxStaticText has been deleted")

    def SetValue(self, *a, **k):
        raise RuntimeError("wrapped C/C++ object of type wxTextCtrl has been deleted")

    def GetValue(self):
        raise RuntimeError("wrapped C/C++ object of type wxTextCtrl has been deleted")

    def Enable(self, *a, **k):
        raise RuntimeError("deleted")

    def Disable(self, *a, **k):
        raise RuntimeError("deleted")

    def SetValue_gauge(self, *a, **k):
        pass


def _tab(board_filename, td):
    tab = rf_gui.RfTab.__new__(rf_gui.RfTab)
    tab.pcb_data = None
    tab.board_filename = board_filename
    tab.get_shared_params = lambda: {}
    tab.get_routing_config = None
    tab.on_complete = None
    tab.append_log = None
    tab.sync_pcb_data_callback = None
    tab._routing_thread = None
    tab._cancel_requested = False
    tab._poll_token = 0
    tab._active_poll = None
    tab._class_rows = {}
    tab._suspend = False
    tab._busy_tick = 0
    tab._busy_started = None
    tab._last_output_path = None
    tab._ui_alive = True
    tab.status_text = _DeadCtrl()
    tab.results_text = _DeadCtrl()
    tab.progress_bar = _DeadCtrl()
    tab.apply_btn = _DeadCtrl()
    tab.route_btn = _DeadCtrl()
    tab.suggest_cans_btn = _DeadCtrl()
    tab.place_cans_btn = _DeadCtrl()
    tab.autoroute_remaining_btn = _DeadCtrl()
    tab.cancel_btn = _DeadCtrl()
    tab._routing_result = None
    return tab


def test_route_complete_applies_without_textctrl(td):
    print("route complete applies copper without live TextCtrl")
    board = os.path.join(td, 'board.kicad_pcb')
    out = os.path.join(td, 'rf_out.kicad_pcb')
    open(board, 'w').write('(kicad_pcb (version 1))\n')
    open(out, 'w').write('(kicad_pcb (version 1) (routed))\n')
    tab = _tab(board, td)
    calls = {'apply': 0, 'persist': 0, 'publish': []}

    def fake_apply(path):
        calls['apply'] += 1
        expect(path == out, f"apply path {path}")
        tab._last_output_path = os.path.splitext(board)[0] + '.rf-route.kicad_pcb'
        return 3, 5

    tab._apply_output = fake_apply
    tab._publish_rf_snapshot = lambda p: calls['publish'].append(p) or (
        os.path.splitext(board)[0] + '.rf-route.kicad_pcb')
    tab._persist_live_board = lambda b: calls.__setitem__('persist', 1) or True
    tab._routing_result = {
        'summary': {
            'ok': True,
            'rf_nets': ['RF_OUT'],
            'errors': [],
            'failures': [],
            'geometry': {},
        },
        'output': out,
    }
    tab._on_complete_body()
    expect(calls['apply'] == 1, f"apply called once, got {calls['apply']}")


def test_apply_last_without_textctrl(td):
    print("Apply RF copper without live TextCtrl")
    board = os.path.join(td, 'board.kicad_pcb')
    out = os.path.join(td, 'rf_out.kicad_pcb')
    open(board, 'w').write('(kicad_pcb (version 1))\n')
    open(out, 'w').write('(kicad_pcb (version 1) (routed))\n')
    tab = _tab(board, td)
    tab._last_output_path = out
    calls = {'n': 0}

    def fake_apply(path):
        calls['n'] += 1
        return 1, 2

    tab._apply_output = fake_apply
    tab._on_apply_last(None)
    expect(calls['n'] == 1, f"manual apply called, got {calls['n']}")


def test_place_complete_applies_without_textctrl(td):
    print("place complete applies poses without live TextCtrl")
    board = os.path.join(td, 'board.kicad_pcb')
    out = os.path.join(td, 'cans_out.kicad_pcb')
    open(board, 'w').write('(kicad_pcb (version 1))\n')
    open(out, 'w').write('(kicad_pcb (version 1) (placed))\n')
    tab = _tab(board, td)
    calls = {'place': 0}

    def fake_place(path):
        calls['place'] += 1
        expect(path == out, f"place path {path}")
        tab._apply_locked_skipped = []
        return 2, 0

    tab._apply_placement = fake_place
    tab._routing_result = {
        'kind': 'place_cans',
        'summary': {'notes': ['ok'], 'placements': [{'reference': 'L1'}],
                    'cans': [{'ref': 'SH1'}], 'brief': True},
        'output': out,
    }
    tab._on_place_cans_complete()
    expect(calls['place'] == 1, f"place apply called once, got {calls['place']}")


def test_apply_output_publishes_and_persists(td):
    print("apply_output publishes sidecar and persists board file")
    board = os.path.join(td, 'board.kicad_pcb')
    out = os.path.join(td, 'rf_out.kicad_pcb')
    open(board, 'w').write('(kicad_pcb (version 1))\n')
    open(out, 'w').write('(kicad_pcb (version 1) (copper))\n')
    tab = _tab(board, td)
    published = []
    persisted = []

    class _Board:
        def BuildConnectivity(self):
            pass

    fake_pcbnew = types.ModuleType('pcbnew')
    fake_pcbnew.GetBoard = lambda: _Board()
    fake_pcbnew.Refresh = lambda: None
    sys.modules['pcbnew'] = fake_pcbnew

    class _PCB:
        pass

    import kicad_parser
    orig_parse = kicad_parser.parse_kicad_pcb
    kicad_parser.parse_kicad_pcb = lambda path: _PCB()

    def fake_publish(path):
        published.append(path)
        dest = os.path.splitext(board)[0] + '.rf-route.kicad_pcb'
        open(dest, 'w').write(open(path).read())
        return dest

    tab._publish_rf_snapshot = fake_publish
    tab._persist_live_board = lambda b: persisted.append(b) or True

    import kicad_routing_plugin.result_apply as ra
    orig_apply = ra.apply_copper
    ra.apply_copper = lambda board, result_pcb, pcbnew: {
        'tracks_added': 4, 'vias_added': 7}

    try:
        tracks, vias = tab._apply_output(out)
        expect(tracks == 4 and vias == 7, f"counts {tracks},{vias}")
        expect(len(published) == 1, f"published {published}")
        expect(len(persisted) == 1, f"persisted {len(persisted)}")
        side = os.path.splitext(board)[0] + '.rf-route.kicad_pcb'
        expect(tab._last_output_path == side, f"last path {tab._last_output_path}")
        expect(os.path.isfile(side), "sidecar exists")
    finally:
        kicad_parser.parse_kicad_pcb = orig_parse
        ra.apply_copper = orig_apply
        sys.modules.pop('pcbnew', None)


def main():
    with tempfile.TemporaryDirectory() as td:
        for name in ('a', 'b', 'c', 'd'):
            os.makedirs(os.path.join(td, name), exist_ok=True)
        test_route_complete_applies_without_textctrl(os.path.join(td, 'a'))
        test_apply_last_without_textctrl(os.path.join(td, 'b'))
        test_place_complete_applies_without_textctrl(os.path.join(td, 'c'))
        test_apply_output_publishes_and_persists(os.path.join(td, 'd'))
    if FAILS:
        print(f"{len(FAILS)} FAIL")
        for f in FAILS:
            print(' ', f)
        return 1
    print("ALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
