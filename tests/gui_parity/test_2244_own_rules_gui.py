#!/usr/bin/env python3
"""The plugin keeps a board's own rules as the commands do (#2244).

Escalation "board" with no class ceiling keeps the rules a board came with
(tests/test_2244_boards_own_rules.py has the reading of it). The plugin resolves
its sizes, its floors and its write-down in code of its own, so on one board whose
project states rules the route used to break -- a hole 0.254 mm from copper with
vias of 0.45/0.3, nothing nearer than 0.16 mm under a net class of 0.15, no track
under 0.18 -- the REAL dialog (headless) and route.py --escalation board must
agree:

  1. every tab's step is told the same sizes, each raised to the board's rules,
     and to write nothing down, with "Fix DRC settings after routing" ticked; a
     class ceiling beside it is the older reading, which writes
  2. the floors of a descent are the same, and the copper-to-hole distance is
     the live board's, a Board Setup edit that is not saved included
  3. a plan of one route step lays the same copper as the command, KiCad finds no
     error of the route's making on it, and the live board's rules are as they were

    python3 tests/gui_parity/test_2244_own_rules_gui.py
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS
from unittest.mock import patch

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'tests'),
             os.path.join(REPO, 'tests', 'stress'), HERE):
    sys.path.insert(0, _sub)

BOARD = os.path.join(REPO, 'kicad_files', 'lvds_converter_dualclk.kicad_pcb')
FAILS = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def stage(td):
    from test_closing_grade import project
    board = os.path.join(td, 'board.kicad_pcb')
    shutil.copy(BOARD, board)
    proj = project(via=0.45, min_clearance=0.16, min_hole_clearance=0.254, min_track_width=0.18)
    with open(board[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump(proj, fh, indent=2)
    return board, proj


def cli_kwargs(board, td):
    """What route.py --escalation board hands batch_route."""
    dump = os.path.join(td, 'kwargs.json')
    r = subprocess.run([shutil.which('python3') or sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'), board,
                        os.path.join(td, 'dumped.kicad_pcb'), '--nets', '*', '--escalation', 'board'], capture_output=True, text=True,
                       cwd=REPO, env=dict(_host_env(), KICAD_DUMP_BATCH_KWARGS=dump), timeout=600)
    if not os.path.isfile(dump):
        raise AssertionError(f'route.py wrote no kwargs dump (exit {r.returncode}):\n{r.stdout[-2000:]}\n{r.stderr[-2000:]}')
    with open(dump, encoding='utf-8') as fh:
        return json.load(fh)


def _host_env():
    from test_gui_engine_parity import _host_env as env
    return env()


def the_dialog(board_path, td):
    import pcbnew
    import fab_tiers as ft
    from design_rules import DesignRules
    from kicad_parser import build_pcb_data_from_board
    from kicad_routing_plugin import ai_plan, swig_gui
    cli = cli_kwargs(board_path, td)
    board = pcbnew.LoadBoard(board_path)
    with patch.object(pcbnew, 'GetBoard', return_value=board):
        pcb_data = build_pcb_data_from_board(board)
        dlg = swig_gui.RoutingDialog(None, pcb_data, board_path)
        try:
            dlg.reset_params_to_defaults()
            ai_plan.apply_step_params({'action': 'route', 'params': {'escalation': 'board'}}, dlg)
            check('the box "Fix DRC settings after routing" is ticked', dlg.fix_drc_check.GetValue())
            route = dlg._build_routing_config([], ['F.Cu', 'B.Cu'])
            keys = ('clearance', 'track_width', 'via_size', 'via_drill', 'hole_to_hole_clearance')
            print('1. the sizes of every tab')
            check("route.py's sizes are the board's rules", [cli[k] for k in keys] == [0.16, 0.18, 0.45, 0.3, 0.25], {k: cli[k] for k in keys})
            check('the Route tab is told the same', all(abs(route[k] - cli[k]) < 1e-9 for k in keys), {k: (route[k], cli[k]) for k in keys})
            check('...and to write nothing down', route['fix_drc_settings'] is False and cli['fix_drc_settings'] is False)
            for tab in ('differential_tab', 'planes_tab', 'fanout_tab'):
                sp = getattr(dlg, tab).get_shared_params()
                own = [k for k in keys if k in sp]
                check(f'the {tab} is told the same', own and all(abs(sp[k] - cli[k]) < 1e-9 for k in own) and sp['fix_drc_settings'] is False,
                      {k: (sp[k], cli[k]) for k in own + ['fix_drc_settings']})
            print('2. the floors, and the holes of the live board')
            with contextlib.redirect_stdout(io.StringIO()):
                ft.set_fab_tier_from_config(route)
                gui = ft.get_escalation_policy()[1]
                want = ft.set_policy_from_args(NS(escalation='board', clearance=0.16), board_path)
                ft.set_fab_tier_from_config(route)
            check('the same floors as the command', gui == want, f'{gui} vs {want}')
            kept = DesignRules.from_pcbnew(board, pcb_data).kept_board_holes
            board.GetDesignSettings().m_HoleClearance = pcbnew.FromMM(0.3)
            edited = DesignRules.from_pcbnew(board, pcb_data).kept_board_holes
            check("the copper-to-hole distance is the live board's, an unsaved edit included", (kept, edited) == (0.254, 0.3), (kept, edited))
            dlg.clearance_check.SetValue(True)
            dlg.clearance.SetValue(0.15)
            dlg.clearance_ceiling_check.SetValue(True)
            route = dlg._build_routing_config([], ['F.Cu', 'B.Cu'])
            check('a class ceiling beside it is the older reading, which writes', route['fix_drc_settings'] is True
                  and abs(route['clearance'] - 0.15) < 1e-9, (route['fix_drc_settings'], route['clearance']))
        finally:
            dlg.Destroy()
            ft.set_escalation_policy('fab')


def a_plan(board, proj, td):
    print('3. one route step, by the command and by a plan')
    import replay_plan_vs_run as R
    from closing_grade import closing_grade, said
    from test_gui_engine_parity import compare_copper
    cli = os.path.join(td, 'cli.kicad_pcb')
    r = subprocess.run([shutil.which('python3') or sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'), board, cli,
                        '--nets', '*', '--escalation', 'board'], capture_output=True, text=True, cwd=REPO, env=_host_env(), timeout=900)
    if r.returncode:
        raise AssertionError(r.stdout[-2000:] + r.stderr[-2000:])
    res = R.replay({'input_board': board}, [{'action': 'route', 'params': {'escalation': 'board'}, 'nets': ['*']}], td, snapshots=True)
    if res.get('aborted') or res.get('completed') != 1:
        raise AssertionError(f"the plan did not run: {res.get('aborted')}, {res.get('completed')} step(s)")
    gui = os.path.join(td, 'gui.kicad_pcb')
    R._copy_board_with_siblings(res['live_board'], gui)
    check('the same copper, to the piece', compare_copper(cli, gui))
    for name, out in (('the command', cli), ('the plan', gui)):
        g = closing_grade(out, board)
        check(f"{name}: KiCad finds no error of the route's making", g['by'] and not g['errors'], said(g))
        check(f"{name}: the project's rules are as they came", not g['lowered'], g['lowered'])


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
    with tempfile.TemporaryDirectory(prefix='krt-ownrules-') as td:
        board, proj = stage(td)
        the_dialog(board, td)
        a_plan(board, proj, td)
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: both fronts keep the rules a board came with')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
