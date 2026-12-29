#!/usr/bin/env python3
"""The Differential tab lists the pairs that every step takes for one, names those that are none, and records what the AI found (#2027).

  python3 tests/gui_parity/test_2027_not_paired_by_name_gui.py

On the board as pcbnew loads it, in a hidden window:
1. the list has the pairs that board_pairs tells on the file: by their names, and by names and pins;
2. the line under it names the couples that are no pair for all their names, its tooltip why; it takes no more width than the list, and a board
   without such a couple has no line;
3. what the Ask AI button brings back goes on record on the open board: the rejected pair goes, one whose names say nothing comes, is checked, and
   every step reads it there.
Exits 77 without KiCad's python.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile
import types

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [REPO, os.path.join(REPO, 'tests'), os.path.join(REPO, 'py_router')]
os.environ['WXSUPPRESS_SIZER_FLAGS_CHECK'] = '1'
FAILS = []


def ok(cond, label):
    print(f"  {'PASS' if cond else 'FAIL'}  {label}")
    if not cond:
        FAILS.append(label)


def _reexec_into_kicad(why):
    from kicad_locate import kicad_python_candidates
    here = os.path.realpath(sys.executable)
    for cand in kicad_python_candidates():
        if not os.path.exists(cand) or os.path.realpath(cand) == here:
            continue
        if subprocess.run([cand, '-c', 'import pcbnew, wx'], capture_output=True).returncode == 0:
            print(f"(re-running under KiCad's python: {cand})", flush=True)
            return subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode
    print(f"SKIP: needs KiCad's python (pcbnew + wx), and none was found: {why}")
    return 77


def main():
    try:
        import pcbnew
        import wx
    except Exception as e:                                     # noqa: BLE001
        return _reexec_into_kicad(e)
    app = wx.App(False)                                        # noqa: F841 (kept while the windows live)
    wx.Log.SetActiveTarget(wx.LogStderr())
    from board_pairs import board_pairs
    from kicad_parser import build_pcb_data_from_board, parse_kicad_pcb
    from kicad_routing_plugin.differential_gui import DifferentialTab, DiffPairSelectionPanel
    from test_board_pairs import text, u
    poles = [u('U1', ('/a_long_sheet_name/V+', 'V+', 'power_in'), ('/a_long_sheet_name/V-', 'V-', 'power_in')), u('U2', ('/a_long_sheet_name/V+',), ('/a_long_sheet_name/V-',))]
    ends = lambda ref: u(ref, ('TX_P', 'TX+'), ('TX_N', 'TX-'), ('USBDP', 'D+'), ('USBDM', 'D-'), ('SIG1',), ('SIG2',))              # noqa: E731
    with tempfile.TemporaryDirectory() as td:
        for tag, parts in (('poles', [ends('U3'), ends('U4'), *poles]), ('plain', [ends('U3'), ends('U4')])):
            path = os.path.join(td, tag + '.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(text(parts))
            with contextlib.redirect_stdout(io.StringIO()):
                board = pcbnew.LoadBoard(path)
                live, want = build_pcb_data_from_board(board), board_pairs(parse_kicad_pcb(path))
            frame = wx.Frame(None, size=(330, 460))
            panel = DiffPairSelectionPanel(frame, live)
            sizer = wx.BoxSizer(wx.VERTICAL)
            sizer.Add(panel, 1, wx.EXPAND)
            frame.SetSizer(sizer)
            frame.Layout()
            panel.Layout()
            shown = lambda: [panel.pair_list.GetString(i) for i in range(panel.pair_list.GetCount())]                                    # noqa: E731
            ok(shown() == ['TX_P/N', 'USBD_P/N'] == sorted(f'{q.base}_P/N' for q in want.pairs), f'{tag}: the list has the pairs of the file: {shown()}')
            line = panel.no_pair_line
            ok(line.IsShown() == bool(want.none) == (tag == 'poles'), f'{tag}: a line where a couple is none, none where not')
            if want.none:
                ok(line.GetLabelText() == 'No pair, for all their names: V+ / V-', f'{tag}: {line.GetLabelText()!r}')
                ok(line.GetToolTipText().split('\n') == [f'{q.p} / {q.n}: {q.why}' for q in want.none] and "a supply's" in line.GetToolTipText(), f'{tag}: the tooltip says why')
                ok(line.GetSize().width == panel.pair_list.GetSize().width, f'{tag}: as wide as the list')
            pcbnew.GetBoard = lambda: board
            said = []
            tab = types.SimpleNamespace(board_filename=path, pcb_data=live, append_log=said.append, pair_panel=panel)
            tab._record_pairs = lambda parsed: DifferentialTab._record_pairs(tab, parsed)
            with contextlib.redirect_stdout(io.StringIO()):
                DifferentialTab._apply_diff_pairs_recommendation(tab, 'confirm:USBD;reject:TX;custom:SIG1|SIG2')
            its = board_pairs(live)
            ok(its.recorded and {(q.p, q.n) for q in its.pairs} == {('USBDP', 'USBDM'), ('SIG1', 'SIG2')}, f'{tag}: what the AI found is on record on the open board: {its.pairs}')
            checked = {panel.pair_list.GetString(i) for i in range(panel.pair_list.GetCount()) if panel.pair_list.IsChecked(i)}
            ok(shown() == ['SIG1~SIG2_P/N', 'USBD_P/N'] and checked == set(shown()), f'{tag}: the list has it, checked: {shown()}, {checked}')
            ok('TX_P / TX_N: the record of the board does not have it (identify-diff-pairs)' in line.GetToolTipText(), f'{tag}: the rejected pair is named below it: {line.GetToolTipText()!r}')
            ok(not any('ignored' in s or 'no usable' in s for s in said) and any('is recorded on the board: pair 2' in s for s in said), f'{tag}: said so: {said}')
            frame.Destroy()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
