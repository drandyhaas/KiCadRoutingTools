#!/usr/bin/env python3
"""The AI tab starts Codex as it should, shown on a stand-in program that records how it was started (#2138).

  python3 tests/gui_parity/test_2138_codex_stand_in_gui.py

Another company's program is started from the plugin, on the user's own account; the real one is never called here. In the real tabs, in a
hidden window, with fixtures/stand_in_codex.py as `codex` on the PATH:

1. HOW IT IS STARTED: with a list of arguments of ours and the prompt, no path of the board or its folder among the others; in a folder made
   for the run, which is gone after it, not the plugin's nor the board's; with nothing on stdin (but the prompt, for a Windows .cmd); its
   sandbox on, its commands' view of keys closed, no transcript kept;
2. what it says comes into the transcript as it says it, its RESULT= to the tab; a retry it recovers from is no failure; one that is not
   logged in is told how; no key of the environment is written anywhere we write;
3. where there is no such program the tab says so and its buttons are off;
4. the placement tab says in one line why it needs Claude Code: where Codex is picked there, and where Codex is there and Claude Code is not.

Exits 77 without KiCad's python.
"""
import json
import os
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [REPO, HERE, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools')]
os.environ['WXSUPPRESS_SIZER_FLAGS_CHECK'] = '1'
FAILS = []
SECRET = 'not-a-real-key-4711'


def ok(cond, label, got=''):
    print(f"  {'PASS' if cond else 'FAIL'}  {label}" + ('' if cond or got == '' else f'\n        {got}'))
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
        import pcbnew  # noqa: F401
        import wx
    except Exception as e:                                     # noqa: BLE001
        return _reexec_into_kicad(e)
    app = wx.App(False)                                        # noqa: F841 (kept while the windows live)
    wx.Log.SetActiveTarget(wx.LogStderr())
    from kicad_parser import parse_kicad_pcb
    from kicad_routing_plugin.ai_backend import ANALYSIS_CONSTRAINT, BACKENDS, BACKEND_IDS
    from kicad_routing_plugin.ai_gui import AITab
    from kicad_routing_plugin.placement_gui import PlacementTab
    from wx_pump import run_until
    codex, claude = BACKENDS['codex'], BACKENDS['claude']
    with tempfile.TemporaryDirectory() as td:
        bin_, where = os.path.join(td, 'bin'), os.path.join(td, 'a & b')
        os.mkdir(bin_), os.mkdir(where)
        board, record = os.path.join(where, 'b.kicad_pcb'), os.path.join(td, 'record.json')
        with open(os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb'), 'rb') as src, open(board, 'wb') as dst:
            dst.write(src.read())
        stand_in, shim = os.path.join(HERE, 'fixtures', 'stand_in_codex.py'), os.path.join(bin_, 'codex' + ('.cmd' if os.name == 'nt' else ''))
        with open(shim, 'w') as f:
            f.write(f'@echo off\r\n"{sys.executable}" "{stand_in}" %*\r\n' if os.name == 'nt' else f'#!/bin/sh\nexec "{sys.executable}" "{stand_in}" "$@"\n')
        os.chmod(shim, 0o755)
        path = os.environ['PATH']
        os.environ.update(PATH=bin_ + os.pathsep + path, KRT_STAND_IN_RECORD=record, OPENAI_API_KEY=SECRET)
        codex.candidates = claude.candidates = ()                              # (none of this machine's own)
        logged, frame = [], wx.Frame(None)
        tab = AITab(frame, board, log_callback=logged.append)

        def run(extra=''):
            if os.path.exists(record):
                os.remove(record)
            tab._start_run('review-routed-board', board, ANALYSIS_CONSTRAINT + extra, 'review', 'Running ...')
            assert run_until(lambda: not tab.cancel_btn.IsEnabled(), 60), 'BROKEN TEST: the run did not end'
            with open(record, encoding='utf-8') as f:
                return json.load(f)

        print('1. how it is started')
        tab.set_backend_value('codex')
        ok(tab.get_backend_value() == 'codex' and f'Codex CLI found: {shim}' in tab.output_ctrl.GetValue() and tab.review_btn.IsEnabled(), 'chosen, found and ready')
        tab.set_model_value('a-model')
        tab.set_effort_value('high')
        got = run()
        on_stdin = os.name == 'nt'
        prompt = got['prompt']
        ok(got['argv'] == ['exec', '--json', '--color', 'never', '--ephemeral', '--skip-git-repo-check', '--sandbox', 'workspace-write',
                           '--config', 'sandbox_workspace_write.network_access=true', '--config', 'shell_environment_policy.ignore_default_excludes=false',
                           '--model', 'a-model', '--config', 'model_reasoning_effort=high', '-' if on_stdin else prompt], 'the arguments are ours, then the prompt', got['argv'][:-1])
        skill = os.path.join(REPO, '.claude', 'skills', 'review-routed-board', 'SKILL.md')
        ok(os.path.isfile(skill) and skill in prompt and board in prompt and ANALYSIS_CONSTRAINT in prompt and f'Change to {REPO} ' in prompt,
           'the prompt names the skill, the board and the folder its commands run from, and says what the run may not do', prompt[:300])
        ok(got['stdin'] == (prompt if on_stdin else ''), 'nothing waits on stdin', got['stdin'][:100])
        cwd = os.path.realpath(got['cwd'])
        ok(cwd == os.path.realpath(got['env']['KRT_DATASHEET_DIR']) and not any(os.path.commonpath([cwd, os.path.realpath(d)]) == os.path.realpath(d) for d in (REPO, where)),
           "in a folder of the run's own, not the plugin's nor the board's", cwd)
        ok(not os.path.exists(got['cwd']), 'which is gone after it, a downloaded datasheet with it')

        print('2. what it says')
        said = tab.output_ctrl.GetValue()
        ok('  -> Bash: /bin/zsh' in said and '[ok] Board: b.kicad_pcb' in said and '  -> WebSearch: a part datasheet' in said and 'The report of the stand-in.' in said, 'as it says it', said[-600:])
        ok('Codex: Reconnecting... 1/5' in said and tab.parsed_ctrl.GetValue().strip() != '' and 'PASS' in tab.parsed_ctrl.GetValue(), 'a retry is no failure, the RESULT= is read', tab.parsed_ctrl.GetValue())
        run(' FAIL_LOGIN')
        said = tab.output_ctrl.GetValue()
        ok('401 Unauthorized' in said and 'run `codex login`' in said, 'not logged in: how to', said[-300:])
        ok(SECRET not in said + ''.join(logged) + json.dumps(tab.get_plan_state()) and all(SECRET not in a for a in got['argv']), 'no key in the transcript, the log, what is saved, or the arguments')

        print('4. the placement tab')
        claude.find_cli = lambda: shim
        place = PlacementTab(wx.Frame(None), parse_kicad_pcb(board), board)
        place.backend_choice.SetSelection(BACKEND_IDS.index('codex'))
        place._on_backend_choice(None)
        why = place.status_text.GetLabel()
        ok(why.startswith('Placement needs Claude Code, not Codex: ') and "KiCad's own check" in why and '\n' not in why and place.get_backend_value() == 'claude' and place.place_btn.IsEnabled(),
           'Codex picked: why not, and Claude Code stays', why)
        # (this machine may have the others, and not on the PATH)
        for i in BACKEND_IDS:
            if i != 'codex':
                BACKENDS[i].find_cli = lambda: None
        os.environ['PATH'] = bin_
        place = PlacementTab(wx.Frame(None), parse_kicad_pcb(board), board)
        ok(place.status_text.GetLabel() == why and not place.place_btn.IsEnabled() and not place.place_route_btn.IsEnabled(), 'only Codex there: the buttons are off and the line says why', place.status_text.GetLabel())

        for i in BACKEND_IDS:
            if i != 'codex':
                del BACKENDS[i].find_cli

        print('3. no such program')
        os.environ['PATH'] = os.path.join(td, 'nothing')
        tab._refresh_backend_ui()
        ok('Codex CLI not found. Install it (https://developers.openai.com/codex/cli)' in tab.output_ctrl.GetValue() and not tab.review_btn.IsEnabled(), 'said, and the buttons are off')
        os.environ['PATH'] = path
        frame.Destroy()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
