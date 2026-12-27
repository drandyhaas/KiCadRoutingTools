#!/usr/bin/env python3
"""The Differential tab says which pairs its list does not have, for the names of their nets make none (#2027).

  python3 tests/gui_parity/test_2027_not_paired_by_name_gui.py

route_diff.py warns of such a pair where it is asked to route it. The tab asks for the pairs of its list alone, so its step never does: the
line under the list has to. On the board as pcbnew loads it, in a hidden window: the line names the pair the command line names, its tooltip
gives the labels, it takes no more width than the list, and a board without such a pair has no line. Exits 77 without KiCad's python.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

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
    from kicad_parser import build_pcb_data_from_board, parse_kicad_pcb
    from kicad_routing_plugin.differential_gui import DiffPairSelectionPanel
    from net_queries import near_miss_diff_pairs, near_miss_text
    from test_diff_pair_detection import board_text
    usb = [('D+', '/USBDP'), ('D-', '/USBDM')]
    lanes = [(f'{way}{i}{sign}', f'/a_long_sheet_name/SS{way}{line}{i}') for way in ('RX', 'TX') for i in (1, 2) for sign, line in ('+P', '-N')]
    other = [('TX+', 'TX_P'), ('TX-', 'TX_N'), ('+', 'Net-(U1A-+)'), ('-', 'Net-(U1A--)')]
    with tempfile.TemporaryDirectory() as td:
        for tag, pins in (('one', usb + other), ('four', lanes + other), ('none', other)):
            path = os.path.join(td, tag + '.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(board_text(pins))
            with contextlib.redirect_stdout(io.StringIO()):
                live, text = build_pcb_data_from_board(pcbnew.LoadBoard(path)), parse_kicad_pcb(path)
            want = near_miss_diff_pairs(text)
            frame = wx.Frame(None, size=(330, 460))
            panel = DiffPairSelectionPanel(frame, live)
            sizer = wx.BoxSizer(wx.VERTICAL)
            sizer.Add(panel, 1, wx.EXPAND)
            frame.SetSizer(sizer)
            frame.Layout()
            panel.Layout()
            line = panel.near_miss_line
            ok(panel.pair_list.GetCount() == 1, f'{tag}: the list has the pair whose names make one')
            ok(line.IsShown() == bool(want) == (tag != 'none'), f'{tag}: a line where there is a pair to name, none where not')
            if want:
                ok(line.GetToolTipText().split('\n') == [near_miss_text(m) for m in want] and 'labelled' in line.GetToolTipText(),
                   f'{tag}: the tooltip says what the command line says, the labels included')
                ok(line.GetSize().width == panel.pair_list.GetSize().width, f'{tag}: as wide as the list')
            if tag == 'one':
                ok(line.GetLabelText() == 'Not paired by name: USBDP / USBDM', f'{tag}: {line.GetLabelText()!r}')
            frame.Destroy()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
