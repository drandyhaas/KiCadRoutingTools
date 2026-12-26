#!/usr/bin/env python3
"""The window while an engine works: it always says something new, its bar only rises, and Cancel ends the run at once.

One small board, its ground poured, through the REAL headless dialog's Route tab (the plan of all nets, the routes, the
cleanup, what the pour reaches, by KiCad's own fill): run whole;
then, opened anew, cancelled at three places and run whole again; the Log tab under a worker that prints and computes;
and a worker in one long compiled call after another. What is graded is what a user sees: the status text and the bar as they stand whenever the main loop could
paint them (a 50 ms timer, which fires only while the window lives).

  - no long stretch without a change of the text or the bar, nor one in which the window does not answer
  - the bar never falls, and reaches its end with the run
  - Cancel is answered at once ("Cancelling...", which no later report of the engine replaces) and ends the run soon;
    the board is as it was, and so is the dialog's own model of it, which the Planes and Fanout tabs start from
  - the run after them lays the copper of the run that had none before it
  - the lines a busy worker prints leave the window alive, and each reaches the log in its order
  - calls that hold the interpreter for their whole length, one after another, hold the window for two or three of them

The limits are shares of the whole run's own time (with a floor of seconds), so a loaded machine moves them along.

ipc-migration: the live board is the stand-in of fake_ipc_board.py over a copy of the board, a new one for each dialog
(a REAL KiCad in the api-server lane, where every read and commit crosses the socket).

Needs a python with wx + kipy: launched under any other, it re-execs into one
(`headless_plan.reexec_into_kicad`), and exits 77 only when there is none.

    python3 tests/gui_parity/test_progress_and_cancel_gui.py
"""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), HERE]
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}", file=sys.__stdout__, flush=True)
    if not cond:
        FAILS.append(msg)


def copper(pcb):
    """every track and via, by place"""
    r = lambda *v: tuple(round(x, 4) for x in v)                                          # noqa: E731
    return (sorted((*sorted((r(s.start_x, s.start_y), r(s.end_x, s.end_y))), r(s.width), s.layer, s.net_id)
                   for s in pcb.segments if not getattr(s, 'graphic', False)),
            sorted((r(v.x, v.y, v.size, v.drill), v.net_id) for v in pcb.vias))


class Seen:
    """What the Route tab shows, [(time, text, bar)] at each change, and the longest time the window was not alive."""

    def __init__(self, dlg, wx):
        self.dlg, self.log, self.stall, self.t = dlg, [], 0.0, time.monotonic()
        self.timer = wx.Timer(dlg)
        dlg.Bind(wx.EVT_TIMER, self.look, self.timer)
        self.timer.Start(50)
        self.look()

    def look(self, _event=None):
        now = time.monotonic()
        self.stall, self.t = max(self.stall, now - self.t), now
        bar = self.dlg.progress_bar
        got = self.dlg.status_text.GetLabel(), bar.GetValue() / (bar.GetRange() or 1)
        if not self.log or self.log[-1][1:] != got:
            self.log.append((now, *got))

    def silent(self, t0, t1):
        """(the longest stretch without a change between two times, what stood there)"""
        its = [(t, s) for t, s, _b in self.log if t0 <= t <= t1]
        return max(((b - a, s) for (a, s), b in zip(its, [t for t, _s in its[1:]] + [t1])), default=(t1 - t0, ''))


def main():
    try:
        import kipy                                            # noqa: F401
        import wx
    except Exception as e:                                     # noqa: BLE001
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f"SKIP: needs a python with wx + kipy, and none was found: {e}")
        return 77
    import fake_ipc_board
    import kicad_parser
    from copy_board import copy_board
    from wx_pump import run_until
    from kicad_routing_plugin import routing_dialog
    from kicad_routing_plugin.ai_plan import apply_step_params, apply_step_selection
    from kicad_routing_plugin.gui_utils import CANCELLING, WorkerReports

    app = wx.App(False)                                        # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    wx.MessageBox = lambda *a, **k: wx.OK
    tmp = tempfile.mkdtemp()
    path = os.path.join(tmp, 'board.kicad_pcb')
    subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route_planes.py'), BOARD, path,
                    '--nets', 'GND', '--plane-layers', 'B.Cu'], check=True, stdout=subprocess.DEVNULL)
    step = {'action': 'route', 'nets': ['*'], 'params': {}}
    boards = []

    def dialog():
        boards.append(os.path.join(tmp, f'live{len(boards)}.kicad_pcb'))
        copy_board(path, boards[-1])
        board = fake_ipc_board.install(boards[-1])
        dlg = routing_dialog.RoutingDialog(None, kicad_parser.build_pcb_data_from_board(board), boards[-1])
        run_until(lambda: not getattr(dlg, '_initial_load', False), 300)
        dlg._suppress_plane_offer = True
        return board, dlg

    def route(dlg, press_at=None):
        """one run from the button, Cancel clicked once the bar stands at PRESS_AT: (its start, its end, the click or None, what was seen)"""
        dlg.reset_params_to_defaults()
        apply_step_params(step, dlg)
        apply_step_selection(step, dlg, all_steps=[step])
        seen, state = Seen(dlg, wx), {'on': False, 'pressed': None}
        t0 = time.monotonic()

        def begin():
            dlg._on_route(None)
            state['on'] = True

        def over():
            if press_at is not None and state['on'] and state['pressed'] is None and seen.log[-1][2] >= press_at:
                state['pressed'] = time.monotonic()
                dlg._on_cancel_or_close(None)
                seen.look()
            return state['on'] and dlg.route_btn.IsEnabled()
        wx.CallAfter(begin)
        done = run_until(over, 1200, poll_ms=20)
        t1 = time.monotonic()
        seen.look()
        seen.timer.Stop()
        assert done, 'the run did not end in 20 minutes'
        return t0, t1, state['pressed'], seen

    def beside(work, *args):
        """WORK(its reports, *ARGS) on a worker thread and the tab's poll beside it, as a run has them: what was seen"""
        dlg._cancel_requested = False
        reports = WorkerReports(dlg)
        worker = threading.Thread(target=work, args=(reports, *args), daemon=True)
        seen = Seen(dlg, wx)
        worker.start()

        def over():
            reports.show()
            return not worker.is_alive()
        assert run_until(over, 300, poll_ms=100), 'BROKEN TEST: the worker did not end'
        seen.timer.Stop()
        return seen

    def prints(reports, lines):
        """computes and prints, asking now and then whether it is cancelled"""
        for ln in lines:
            t = time.perf_counter()
            while time.perf_counter() - t < 0.002:
                pass
            dlg._append_log(ln + '\n')
            reports.cancelled()

    def holds(reports, call, n, took):
        """N calls that hold the interpreter from their first moment to their last, a report between two"""
        for i in range(n):
            t = time.monotonic()
            sum(range(call))
            took.append(time.monotonic() - t)
            reports.progress(i + 1, n, 'one search after another')

    live = lambda board: copper(kicad_parser.build_pcb_data_from_board(board))             # noqa: E731
    with contextlib.redirect_stdout(io.StringIO()):
        board, dlg = dialog()
        was = live(board)
        t0, t1, _p, seen = route(dlg)
        whole, alone, model = t1 - t0, live(board), copper(dlg.pcb_data)
        lines = [f'line {i} of a busy worker' for i in range(3000)]
        flood = beside(prints, lines)
        came = run_until(lambda: lines[-1] in dlg.log_text.GetValue(), 30)
        text = dlg.log_text.GetValue()
        t = time.monotonic()
        sum(range(10 ** 7))
        took = []
        held = beside(holds, int(0.5e7 / (time.monotonic() - t)), 16, took)
        dlg.Destroy()
        board, dlg = dialog()
        # (by the bar, not by the first run's time: the runs after it are faster, and a late Cancel found one over)
        cuts = [route(dlg, at) + (live(board), copper(dlg.pcb_data)) for at in (0.1, 0.5, 0.75)]
        route(dlg)
        again = live(board)

    share = lambda frac, least: max(least, frac * whole)                                   # noqa: E731
    print(f"a whole run: {whole:.1f} s, {len(seen.log)} changes on the screen")
    gap, what = seen.silent(t0, t1)
    ok(gap <= share(0.25, 5.0), f"the longest stretch without news: {gap:.1f} s ({what!r})")
    ok(seen.stall <= share(0.15, 3.0), f"the longest the window did not answer: {seen.stall:.1f} s")
    bars = [b for _t, _s, b in seen.log[1:]]
    falls = [round(a, 2) for a, b in zip(bars, bars[1:]) if b < a]
    ok(not falls, f"the bar only rises{f': it fell from {falls}' if falls else ''}")
    full = next((t for t, _s, b in seen.log[1:] if b >= 1.0), None)
    ok(full is not None and t1 - full <= share(0.05, 1.0), "...and reaches its end when the run does")
    ok(len(alone[0]) > len(was[0]) and alone == model, f"it routed the board: {len(alone[0])} tracks, {len(alone[1])} vias; the dialog's model is the board")
    for (a, b, press, s, there, mine) in cuts:
        ok(press is not None and b - press <= share(0.25, 4.0), f"cancelled after {press - a:.1f} s: ended {b - press:.1f} s later")
        said = [x for t, x, _b in s.log if t >= press]
        ok(said[:1] == [CANCELLING] and set(said) <= {CANCELLING, 'Cancelled'},
           f"...{CANCELLING!r} stood till then" + (f', and {sorted(set(said))[:4]}' if len(set(said)) > 2 else ''))
        ok(there == was, "...the board is as it was")
        ok(mine == was, "...and so is the dialog's model of it")
    ok(again == alone, "a run after them lays what a run alone lays")
    ok(came and flood.stall <= 3.0, f"{len(lines)} lines a busy worker prints: the window never still for more than {flood.stall:.1f} s")
    at = [text.find(ln + '\n') for ln in lines[::100]]
    ok(min(at) >= 0 and at == sorted(at), "...and each in the log in its order")
    ok(held.stall <= 3 * max(took) + 0.5, f"{len(took)} compiled calls of {max(took):.1f} s: the window never still for more than {held.stall:.1f} s")
    shutil.rmtree(tmp, ignore_errors=True)
    print('\n' + (f'FAILED: {len(FAILS)}' if FAILS else 'ALL PASS'))
    sys.stdout.flush()
    os._exit(1 if FAILS else 0)


if __name__ == '__main__':
    sys.exit(main())
