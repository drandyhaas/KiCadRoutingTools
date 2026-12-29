#!/usr/bin/env python3
"""The lines by which a chip reads a current over a resistor (py_router/sense_lines.py; tests/test_sense_lines.py has the board and the reading of it) are laid and held from
the plugin as from the commands: a KiCad group `sense:<REF>.<PAD>` stands on the open board for each, and the next step that reads that board keeps the net's other copper off it.

  1. one route step, by route.py and by a plan in the REAL dialog (headless): the same copper to the piece, and the same groups, held as such by whoever reads the board;
  2. the copper of a routed file put on the open board (the Apply of the Autoroute and Placement tabs): its groups come along, with the tracks they hold.

    python3 tests/gui_parity/test_sense_lines_gui.py

Re-execs into KiCad's python; exits 2 without it, no self-skip.
"""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'py_placer'), os.path.join(REPO, 'tests'),
             os.path.join(REPO, 'tests', 'stress'), HERE):
    sys.path.insert(0, _sub)

FAILS = []
SIZES = {'track_width': 0.15, 'clearance': 0.15, 'via_size': 0.6, 'via_drill': 0.3, 'grid_step': 0.1}


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def main():
    try:
        import pcbnew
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
    import test_sense_lines as T
    from test_gui_engine_parity import _host_env, compare_copper
    held = lambda path: sorted((b.name, len(b.segments), len(b.vias), sorted(p.component_ref for p in b.sense_pads), b.reason) for b in T.parsed(path).sense_branches)      # noqa: E731
    with tempfile.TemporaryDirectory(prefix='krt-sense-') as td:
        cli, gui, applied = (os.path.join(td, f'{n}.kicad_pcb') for n in ('cli', 'gui', 'applied'))
        given = T.board(td, 'board', T.READING)
        # (as KiCad saves it, for both: it puts the parts in the order of their uuids, and which of its pads a net is searched from goes by the order in the file)
        import tool_records
        tool_records.save_board(pcbnew.SaveBoard, given, pcbnew.LoadBoard(given))
        flags = [w for k, v in SIZES.items() for w in ('--' + k.replace('_', '-'), str(v))]
        r = subprocess.run([shutil.which('python3') or sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'), given, cli, '--nets', '*', *flags],
                           capture_output=True, text=True, cwd=REPO, env=_host_env(), timeout=600)
        if r.returncode or not held(cli):
            raise AssertionError('route.py laid no line, or held none: ' + r.stdout[-3000:] + r.stderr[-2000:])
        res = R.replay({'input_board': given}, [{'action': 'route', 'params': SIZES, 'nets': sorted(n.name for n in T.parsed(given).nets.values() if n.name)}], td, snapshots=True)
        if res.get('aborted') or res.get('completed') != 1:
            raise AssertionError(f"the plan did not run: {res.get('aborted')}, {res.get('completed')} step(s)")
        R._copy_board_with_siblings(res['live_board'], gui)
        check('1. the same copper, to the piece', compare_copper(cli, gui))
        check('1. the same lines in their groups', held(gui) == held(cli) and len(held(gui)) == 2 and all(h[4] is None for h in held(gui)), f'{held(cli)} by the command, {held(gui)} by the plugin')

        from kicad_routing_plugin.placement_gui import PlacementTab
        board = pcbnew.LoadBoard(given)
        with contextlib.redirect_stdout(io.StringIO()):
            PlacementTab._apply_copper(None, board, T.parsed(cli), pcbnew)
            tool_records.save_board(pcbnew.SaveBoard, applied, board)
        check('2. an applied file brings its groups', held(applied) == held(cli), f'{held(cli)} in the file, {held(applied)} on the board')
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: both fronts lay and hold the same lines')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
