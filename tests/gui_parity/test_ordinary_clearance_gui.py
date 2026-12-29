#!/usr/bin/env python3
"""What the ordinary nets of a board are asked, by which a net class that asks more is told (fab_tiers.asks_more): the open board reads
it as the board's file does, before and after a tab's writeback lowers the classes.

The commands read it off the project and the nets of the board file (list_nets.board_ordinary_clearance), the plugin off the open board
(fix_kicad_drc_settings.live_ordinary_clearance): net classes as KiCad resolves them, pads counted on it. On the three boards of
tests/test_autoroute_classes_apart.py (0.): the value, the classes that the Clearance ceiling then leaves, and the value again. And the
Autorouter tab says at the end of a run, as the command does, which of these classes kept their distance and which nets came nearer.

    python3 tests/gui_parity/test_ordinary_clearance_gui.py
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests'), HERE):
    sys.path.insert(0, _sub)

FAILS = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def last_words():
    import wx
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    from kicad_routing_plugin.autoroute_gui import AutorouteTab
    text = AutorouteTab(wx.Frame(None), None)._final_summary({
        'final_step': 'step09_ground.kicad_pcb', 'final_tag': 'ground', 'output': os.path.join(tempfile.gettempdir(), 'none.kicad_pcb'), 'open': 0, 'open_nets': [], 'drc': 1,
        'classes_apart': {'HV': {'clearance': 0.75, 'nets': ['A', 'B']}, 'RF': {'clearance': 0.2, 'nets': ['C']}},
        'nearer_than_class': [{'class': 'HV', 'asks_mm': 0.75, 'net': 'A', 'nearest_mm': 0.1, 'beside': 'GND', 'at': [1.0, 2.0], 'places': 3}]})
    check("the Autorouter tab names the net that came nearer than its class asks, how near and beside what",
          'Net class HV asks 0.75 mm' in text and ': 1 of its 2 net(s) did not close at that and stand nearer, A 0.1 mm beside GND at (1, 2)' in text, text)
    check('...and the class whose nets keep it', 'Net class RF asks 0.2 mm' in text and ': its 1 net(s) keep it.' in text, text)


def main():
    try:
        import pcbnew
    except ImportError as exc:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f'ERROR: KiCad Python with pcbnew is required: {exc}')
        return 2
    import test_autoroute_classes_apart as T
    from fix_kicad_drc_settings import apply_targets_to_board, compute_targets, live_ordinary_clearance
    from list_nets import board_ordinary_clearance
    for most, asks, ordinary, apart in T.MEASURED:
        with tempfile.TemporaryDirectory() as td:
            path = T.measured(td, most, asks)
            board = pcbnew.LoadBoard(path)
            got = live_ordinary_clearance(board), board_ordinary_clearance(path)
            check(f'{most} nets at 0.25, the Default class at {asks}: ordinary is {ordinary} on both', all(abs(g - ordinary) < 1e-9 for g in got), got)
            apply_targets_to_board(board, compute_targets(clearance=0.1), {}, clamp_nondefault_netclasses=True, class_ceiling=0.1)
            ns = board.GetDesignSettings().m_NetSettings
            now = {n: round(ns.GetNetClassByName(n).GetClearance() / 1e6, 6) for n in ('Most', 'HV')}
            want = {'Most': 0.25 if 'Most' in apart else 0.1, 'HV': 0.6}
            check('the ceiling leaves the classes that ask more, and those alone', now == want, now)
            check('the value stands after it', abs(live_ordinary_clearance(board) - ordinary) < 1e-9, live_ordinary_clearance(board))
    last_words()
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: both fronts tell a class that asks more alike')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
