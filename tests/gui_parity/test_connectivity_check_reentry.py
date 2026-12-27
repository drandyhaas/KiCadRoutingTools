#!/usr/bin/env python3
"""The dialog's connectivity check survives a check run inside it.

RoutingDialog._check_connectivity_with_progress calls wx.Yield once per
net, and a pending event can run the same check again inside that Yield
(_deferred_init's refresh, or a tab's on_complete). The nested check sets
the gauge to ITS range. The outer loop's next SetValue then went past that
range, which GTK wx refuses with the "pos <= m_rangeMax" assertion, and the
nets the nested check had cached were checked again.

The method runs here on a stand-in object with a real wx.Gauge and
wx.StaticText (the dialog is not built). wx.Yield is replaced by one that
runs the check again, over 4 of the 10 nets, on its first call:

  1. the outer check finishes without an exception (wx assertion included);
  2. every net is cached;
  3. no net is checked twice;
  4. the gauge counts to 100 again, as the rest of the dialog has it count.

Needs KiCad's python with wx, and a display where wx needs one (GTK).
Re-execs into KiCad's python; exit 77 (a declared skip, not a pass) when
there is none.

    python3 tests/gui_parity/test_connectivity_check_reentry.py
"""
import os
import subprocess
import sys
import types

REPO = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
SKIP_EXIT = 77
FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


def _reexec_into_kicad():
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    from kicad_locate import kicad_python_candidates
    for cand in kicad_python_candidates():
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import pcbnew, wx'],
                          capture_output=True).returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)]
                                    + sys.argv[1:]).returncode)
    print(f"SKIP: no python with pcbnew+wx found (exit {SKIP_EXIT}, not a pass)")
    sys.exit(SKIP_EXIT)


def main():
    try:
        import wx  # noqa: F401
        import pcbnew  # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    import wx
    for p in (os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'py_router'), REPO):
        sys.path.insert(0, p)

    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    from kicad_routing_plugin import swig_gui

    frame = wx.Frame(None)
    dlg = types.SimpleNamespace()
    dlg.progress_bar = wx.Gauge(frame, range=1)
    dlg.status_text = wx.StaticText(frame, label='')
    dlg._connectivity_cache = {}
    dlg.all_nets = [(f'N{i}', i) for i in range(1, 11)]
    calls = []
    dlg._is_net_connected = lambda nid: calls.append(nid) or True
    run = swig_gui.RoutingDialog._check_connectivity_with_progress.__get__(dlg)

    real_yield = swig_gui.wx.Yield
    nested = []

    def yield_reentering():
        if not nested:
            nested.append(True)
            saved = dlg.all_nets
            dlg.all_nets = saved[:4]
            run()
            dlg.all_nets = saved
        return real_yield()

    swig_gui.wx.Yield = yield_reentering
    err = None
    try:
        run()
    except Exception as e:                                  # noqa: BLE001
        err = f'{type(e).__name__}: {str(e).splitlines()[0]}'
    finally:
        swig_gui.wx.Yield = real_yield
    print('connectivity check with a check run inside its first Yield:')
    check('the nested check ran', bool(nested))
    check('the outer check finishes', err is None, err or '')
    check('every net is cached', len(dlg._connectivity_cache) == 10,
          f'{len(dlg._connectivity_cache)}/10')
    twice = sorted(n for n in set(calls) if calls.count(n) > 1)
    check('no net is checked twice', not twice, f'twice: {twice}')
    check('the gauge counts to 100 again', dlg.progress_bar.GetRange() == 100,
          f'to {dlg.progress_bar.GetRange()}')
    frame.Destroy()
    print(f"\n{'ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + ', '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
