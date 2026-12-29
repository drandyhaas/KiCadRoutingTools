#!/usr/bin/env python3
"""A planned route is not thrown out in the plugin either for the bit that joins it to its net's own copper: the plan narrows that bit where it
stands too near, and the open board holds the command's copper (py_router/plan_together.py, neck_ends; tests/test_planned_ends_clear_the_board.py
has the boards and what stands on them).

One route step for each of two boards, by route.py and by a plan in the REAL dialog (headless):

  1. the plugin lays both nets by the plan of all nets, and refuses none of its routes
  2. the same copper after both, to the piece

    python3 tests/gui_parity/test_planned_ends_gui.py
"""
import os
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'tests'),
             os.path.join(REPO, 'tests', 'stress'), HERE):
    sys.path.insert(0, _sub)

FAILS = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def main():
    try:
        import pcbnew  # noqa: F401
        import wx
    except ImportError as exc:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f'ERROR: KiCad Python with wx + pcbnew is required: {exc}')
        return 2
    app = wx.App(False)
    wx.Log.SetActiveTarget(wx.LogStderr())
    assert app is not None
    import replay_plan_vs_run as R
    import test_planned_ends_clear_the_board as T
    from test_gui_engine_parity import _host_env, compare_copper
    for scene in ('beside', 'closed'):
        with tempfile.TemporaryDirectory(prefix='krt-ends-') as td:
            given, cli, gui = (os.path.join(td, f'{n}.kicad_pcb') for n in ('board', 'cli', 'gui'))
            T.build(given, scene)
            r = subprocess.run([shutil.which('python3') or sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'), given, cli,
                                *T.flags(scene)], capture_output=True, text=True, cwd=REPO, env=_host_env(), timeout=600)
            if r.returncode or r.stdout.count('Routed by the plan') != 2:
                raise AssertionError('route.py did not lay both by the plan: ' + r.stdout[-3000:] + r.stderr[-2000:])
            res = R.replay({'input_board': given}, [{'action': 'route', 'params': T.sizes(scene), 'nets': ['A', 'B']}], td, snapshots=True)
            if res.get('aborted') or res.get('completed') != 1:
                raise AssertionError(f"the plan did not run: {res.get('aborted')}, {res.get('completed')} step(s)")
            R._copy_board_with_siblings(res['live_board'], gui)
            with open(os.path.join(td, 'replay.log'), encoding='utf-8', errors='replace') as f:
                said = [line.strip() for line in f if 'Routed by the plan' in line or 'Plan not taken' in line]
            check(f'{scene}: the plugin lays both by the plan', len(said) == 2 and not any('not taken' in s for s in said), said)
            check(f'{scene}: the same copper, to the piece', compare_copper(cli, gui))
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: both fronts keep the planned routes, and lay the same')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
