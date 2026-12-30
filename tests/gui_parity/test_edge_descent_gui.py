#!/usr/bin/env python3
"""The plugin takes the one net a board is too narrow for nearer to its edge as the commands do (py_router/edge_descent.py;
tests/test_edge_descent.py has the reading of it).

The question is the engine's, but the plugin writes the rules of the open board, and reads them for its next step, in code of
its own. Two route steps, by route.py and by a plan in the REAL dialog (headless), on two halves of a board joined by a bridge
1 mm wide:

  1. the same copper after both, to the piece: the net across the bridge joined, the net of the second step held to the
     0.5 mm the board asks
  2. the same rules file, with one rule for that one net; the project, and the open board, ask their 0.5 as before
  3. the Autorouter tab's way: taken over from a finished result, the open board's file has the rule as well, and it is said that KiCad has to read
     that file anew
  4. the same of the rule that holds all we lay to the fab's 0.2 mm where the project asks less (fix_kicad_drc_settings.write_edge_rule): it comes with
     a result that has it, with nothing to say the second time, and goes with one that has it no more; the box "Fix DRC settings" off: neither

    python3 tests/gui_parity/test_edge_descent_gui.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

from under_kicad import under_kicad

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for _sub in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'tests'),
             os.path.join(REPO, 'tests', 'stress'), HERE):
    sys.path.insert(0, _sub)

FAILS = []
STEPS = (['ACROSS', 'LEFT'], ['RIGHT'])


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(label)


def asks_and_rules(board):
    with open(board[:-3] + 'pro', encoding='utf-8') as fh:
        asks = json.load(fh)['board']['design_settings']['rules'].get('min_copper_edge_clearance')
    with open(board[:-3] + 'dru', encoding='utf-8') as fh:
        return asks and round(asks, 4), fh.read()


def main():
    under_kicad(__file__, missing=2)
    import wx
    app = wx.App(False)
    wx.Log.SetActiveTarget(wx.LogStderr())
    assert app is not None
    import replay_plan_vs_run as R
    import test_edge_descent as T
    from test_gui_engine_parity import _host_env, compare_copper
    with tempfile.TemporaryDirectory(prefix='krt-edge-') as td:
        given = T.board(td, 'board')
        last = given
        for k, nets in enumerate(STEPS):
            out = os.path.join(td, f'cli{k}.kicad_pcb')
            r = subprocess.run([shutil.which('python3') or sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'), last, out,
                                '--nets', *nets, '--track-width', '0.2'], capture_output=True, text=True, cwd=REPO, env=_host_env(), timeout=600)
            if r.returncode:
                raise AssertionError(r.stdout[-2000:] + r.stderr[-2000:])
            last = out
        res = R.replay({'input_board': given}, [{'action': 'route', 'params': {'track_width': 0.2}, 'nets': nets} for nets in STEPS], td, snapshots=True)
        if res.get('aborted') or res.get('completed') != len(STEPS):
            raise AssertionError(f"the plan did not run: {res.get('aborted')}, {res.get('completed')} step(s)")
        gui = os.path.join(td, 'gui.kicad_pcb')
        R._copy_board_with_siblings(res['live_board'], gui)
        check('the same copper, to the piece', compare_copper(last, gui))
        a, b = asks_and_rules(last), asks_and_rules(gui)
        check("one rule, for that net, and the project's 0.5 kept", a[0] == 0.5 and a[1].count('(rule ') == 1 and "'ACROSS'" in a[1], a)
        check('...the same by the plan, to the letter', a == b, f'{a} vs {b}')
        import pcbnew
        from edge_descent import rules_beside
        from fix_kicad_drc_settings import edge_rule_beside, write_edge_rule
        from kicad_routing_plugin.result_apply import RULES_ARE_NEW, apply_rules
        fresh = T.board(td, 'open')
        said = apply_rules(pcbnew.LoadBoard(fresh), last)
        check('taken over from a result', rules_beside(fresh) == rules_beside(last) and any('ACROSS' in s for s in said), (rules_beside(fresh), said))
        check('...and the file is said to be new', RULES_ARE_NEW in said, said)
        result, got = T.board(td, 'result'), []
        for declared, fix in ((0.0, False), (0.0, True), (0.0, True), (0.3, True)):
            write_edge_rule(result, declared, verbose=False)
            said = apply_rules(pcbnew.LoadBoard(fresh), result, fix_drc=fix)
            got.append((edge_rule_beside(fresh), RULES_ARE_NEW in said))
        check("4. the rule for all we lay: not with the box off, then taken over, then nothing new, then taken out", got == [(None, False), (0.2, True), (0.2, False), (None, True)], got)
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: both fronts take that net nearer to the edge, and no other')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
