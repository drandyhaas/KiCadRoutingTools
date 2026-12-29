#!/usr/bin/env python3
"""A replayed `autoroute.py --finish --same-net-pad-clearance` keeps its value (#581).

A recorded manifest goes through the real converter, PlanExecutor and headless RoutingDialog; only the autorouter's child
process is replaced, so nothing routes. Both directions: 0.05 and -1 reach the child as given, and a finish step without the
flag, run after them, sends none, so the board's recorded value holds. The Basic tab's own via-in-pad controls do not move.

Needs KiCad python (wx + pcbnew); re-execs into it, exits 77 with a SKIP: reason when there is none.

    python3 tests/gui_parity/test_581_finish_step_gui.py
"""
import json
import os
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), HERE]
FLAG = '--same-net-pad-clearance'
VALUES = (0.05, None, -1, None)            # (each explicit value is followed by an omission)


def main():
    try:
        import pcbnew
        import wx
    except ImportError:
        import test_plan_flags_reach_dialog as t
        t.__file__ = os.path.abspath(__file__)                   # (it re-execs its own __file__)
        t._reexec_into_kicad()
    from copy_board import copy_board
    from kicad_parser import parse_kicad_pcb
    from kicad_routing_plugin import ai_plan, autoroute_gui, gui_utils
    from kicad_routing_plugin.swig_gui import RoutingDialog
    from wx_pump import run_until
    app = wx.App(False)                                          # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    tmp = tempfile.mkdtemp(prefix='krt_581_finish_')
    manifest, plan = os.path.join(tmp, 'redo_commands.sh'), os.path.join(tmp, 'plan.json')
    with open(manifest, 'w', encoding='utf-8', newline='\n') as f:
        f.write('#!/bin/bash\n')
        for i, v in enumerate(VALUES):
            f.write(f'python3 py_router/autoroute.py b{i}.kicad_pcb b{i + 1}.kicad_pcb --finish'
                    + ('' if v is None else f' {FLAG} {v}') + '\n')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'manifest_to_plan.py'), manifest, plan],
                   check=True, capture_output=True)
    with open(plan, encoding='utf-8') as f:
        steps = json.load(f)['steps']
    assert [(s['action'], (s.get('params') or {}).get('same_net_pad_clearance')) for s in steps] == \
        [('finish', v) for v in VALUES], steps

    path = os.path.join(tmp, 'board.kicad_pcb')
    copy_board(os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb'), path)
    board = pcbnew.LoadBoard(path)
    pcbnew.GetBoard = lambda: board
    gui_utils.update_live_drc_floors = lambda *a, **k: []
    dlg = RoutingDialog(None, parse_kicad_pcb(path), path)
    tab, ran, done = dlg.autoroute_tab, [], []
    basic = lambda: (dlg.via_in_pad_check.GetValue(), dlg.same_net_pad_clearance.GetValue())    # noqa: E731

    class Child:
        """Popen's stand-in: keeps the command line and prints nothing."""
        def __init__(self, argv, **kw):
            ran.append(([a for a in argv if str(a).startswith(FLAG)], '--finish' in argv, basic()))
            self.stdout, self.returncode, self.pid = iter(()), 0, 0

        def wait(self, timeout=None):
            return 0

        def poll(self):
            return 0

    def finished():
        """The run's end: no result board to apply, the step just counts as produced."""
        tab._timer.Stop()
        tab._proc, tab._apply_pending = None, False
        gui_utils.mark_plan_step_produced(tab)

    dlg.reset_params_to_defaults()
    want = basic()
    real, tab._finished = autoroute_gui.subprocess.Popen, finished
    try:
        ex = ai_plan.PlanExecutor(dlg, steps, range(len(steps)), on_status=lambda i, s: None,
                                  on_finished=lambda n, r: done.append(r))
        ex.POLL_MS = 10
        autoroute_gui.subprocess.Popen = Child
        ex.start()
        run_until(lambda: bool(done), 60)
    finally:
        autoroute_gui.subprocess.Popen = real
    expected = [([] if v is None else [f'{FLAG}={v}'], True, want) for v in VALUES]
    ok = done == [None] and ran == expected
    print(f"{'PASS' if ok else 'FAIL'}: finished {done}\n  ran  {ran}\n  want {expected}")
    sys.stdout.flush()
    os._exit(0 if ok else 1)                                     # (wx may crash as the interpreter tears it down)


if __name__ == '__main__':
    main()
