#!/usr/bin/env python3
"""A net that every pass of a route step leaves open is asked together with the routes in its way from the plugin as from
the commands, and the plugin puts the answer on the open board: the route it took up gone, both nets laid anew
(py_router/pour_cut_exchange.py; tests/test_open_nets_asked.py has the board and the reading of it).

One route step, by route.py and by a plan in the REAL dialog (headless), with the run's own plan of all nets left out, which
would join the two at once:

  1. the plugin asked, and joined the net
  2. the same copper after both, to the piece

    python3 tests/gui_parity/test_open_nets_gui.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
os.environ['KICAD_PLAN_TOGETHER'] = '0'
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'tests'),
             os.path.join(REPO, 'tests', 'stress'), HERE):
    sys.path.insert(0, _sub)

FAILS = []
SIZES = {'track_width': 0.25, 'clearance': 0.2, 'via_size': 0.6, 'via_drill': 0.3, 'grid_step': 0.1}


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
    import test_open_nets_asked as T
    from test_gui_engine_parity import _host_env, compare_copper
    with tempfile.TemporaryDirectory(prefix='krt-open-') as td:
        given, cli, gui = (os.path.join(td, f'{n}.kicad_pcb') for n in ('board', 'cli', 'gui'))
        T.build(given, {'W': T.ROUTES['W']}, locked='W')
        with open(given[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {'min_copper_edge_clearance': 0.2, 'min_hole_to_hole': 0.2}}}, 'net_settings': {'classes': [
                {'name': 'Default', 'clearance': 0.2, 'track_width': 0.25, 'via_diameter': 0.6, 'via_drill': 0.3,
                 'priority': 2147483647, 'tuning_profile': ''}]}}, f)
        # (as KiCad saves it, for both: it puts the parts in the order of their uuids, new ones at every build, and which of
        # its pads a net is searched from goes by the order in the file)
        import tool_records
        tool_records.save_board(pcbnew.SaveBoard, given, pcbnew.LoadBoard(given))
        flags = [w for k, v in SIZES.items() for w in ('--' + k.replace('_', '-'), str(v))]
        r = subprocess.run([shutil.which('python3') or sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'),
                            given, cli, '--nets', 'X', 'B', '--layers', 'B.Cu', *flags], capture_output=True, text=True, cwd=REPO,
                           env=_host_env(), timeout=600)
        if r.returncode or 'Open nets: 1 of 1 joined' not in r.stdout:
            raise AssertionError('route.py did not ask, or did not join it: ' + r.stdout[-3000:] + r.stderr[-2000:])
        res = R.replay({'input_board': given}, [{'action': 'route', 'params': {**SIZES, 'layers': ['B.Cu']}, 'nets': ['X', 'B']}],
                       td, snapshots=True)
        if res.get('aborted') or res.get('completed') != 1:
            raise AssertionError(f"the plan did not run: {res.get('aborted')}, {res.get('completed')} step(s)")
        R._copy_board_with_siblings(res['live_board'], gui)
        with open(os.path.join(td, 'replay.log'), encoding='utf-8', errors='replace') as f:
            said = [line.strip() for line in f if 'Open nets' in line]
        check('the plugin asked for the net and joined it', any('1 of 1 joined' in s for s in said), said)
        check('the same copper, to the piece', compare_copper(cli, gui))
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: both fronts ask for a net left open, and lay the same')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
