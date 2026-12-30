#!/usr/bin/env python3
"""The Autorouter tab where a run makes a second chain with the bus step (--bus-step-too, autoroute.WithTheBuses), on the REAL tab (headless, never shown), fed the lines
autoroute writes. Nothing routes, so it needs no OR-Tools.

  python3 tests/gui_parity/test_autoroute_tab_second_chain.py

1. the choice of three: off (the default, --no-bus-step), from the start (--bus-step), a second time with it (--bus-step-too); kept by a saved setting, and a
   setting saved when it was a box: ticked is from the start, empty the default; `by_itself`, which stood there unasked for a few days, is the default too;
2. the second chain's row is there from the plan on, before the finer sizes; once it starts, what it means to run stands under it, none taken for the first
   chain's step of the same name, the bar goes back to where the run now is, and the status says that it is the second chain, how long the first has taken and
   which step runs; where the first chain goes on, the status is that one's again;
3. at the end the step that ships is marked, and only that one; the box says what both chains came to, which ships and why, and counts the parts moved by the
   chain that ships alone.

Needs KiCad python (wx); re-execs into it like its siblings, and exits 77 with a SKIP: reason when there is none.
"""
import glob
import json
import os
import subprocess
import sys
import tempfile
import time

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
from kicad_locate import path_version_key  # noqa: E402
del sys.path[0]
KICAD_PYTHONS = [
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3",
    "/usr/bin/python3",
    *sorted(glob.glob(r"C:\Program Files\KiCad\*\bin\python.exe"), key=path_version_key, reverse=True),
]
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail != '' and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)


def _reexec():
    for cand in KICAD_PYTHONS:
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import wx'], capture_output=True).returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode)
    print("SKIP: no python with wx found (this gate needs KiCad's)")
    sys.exit(77)


def main():
    try:
        import wx
    except ImportError:
        _reexec()
        return
    sys.path.insert(0, REPO)
    from kicad_routing_plugin import autoroute_gui as AG
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    tab = AG.AutorouteTab(wx.Frame(None), None)

    print('1. the choice')
    options = next(o for o in vars(tab).values() if hasattr(o, 'cli_args') and hasattr(o, 'bus_step'))
    flags = lambda: [f for f in options.cli_args() if 'bus-step' in f]                # noqa: E731
    first = options.get_config()['bus_step'], flags()
    got = {}
    for key in ('on', 'off', 'too', True, False, None, 'by_itself'):
        options.set_config({'bus_step': key})
        got[key] = options.get_config()['bus_step'], flags()
    check('as it opens the bus step is off, and the CLI is told so', first == ('off', ['--no-bus-step']), first)
    check('each of the three kept and told', (got['on'], got['off'], got['too']) == (('on', ['--bus-step']), ('off', ['--no-bus-step']), ('too', ['--bus-step-too'])), got)
    check('a setting saved when it was a box: ticked is from the start, empty the default; so is the second time that nobody had asked for',
          (got[True][0], got[False][0], got[None][0], got['by_itself'][0]) == ('on', 'off', 'off', 'off'), got)
    options.reset_to_defaults()

    print('2. the rows')
    say = lambda tok, p: tab._handle_line(f"{tok}: {json.dumps(p)}")                  # noqa: E731
    step = lambda tag, state, parent=None, tool='route', **kw: say('AUTOROUTE_STEP', dict(tag=tag, state=state, parent=parent, tool=tool, t=time.time(), **kw))   # noqa: E731
    rows = [{'tag': 'decap', 'tool': 'decap', 'what': '', 'why': '', 'optional': True}, {'tag': 'route', 'tool': 'route', 'what': '', 'why': '', 'optional': False},
            {'tag': 'with_bus', 'tool': 'chain', 'what': 'the whole chain once more', 'why': 'where the bus step finds a bus', 'optional': True},
            {'tag': 'route_floor', 'tool': 'route', 'what': '', 'why': '', 'optional': True}]
    say('AUTOROUTE_PLAN', {'mode': 'full', 'n_nets': 9, 'layers': ['F.Cu', 'B.Cu'], 'rules': {}, 'planes': [], 'parts': [], 'steps': rows})
    tab._refresh_list()
    check('from the plan on: an optional row before the finer sizes', tab._state_label(tab.rows[2]) == 'optional' and tab.rows[2]['tag'] == 'with_bus')
    step('decap', 'done', tool='decap', seconds=1.0, summary={'moved': 5})
    step('route', 'done', seconds=100.0, result='1 open, 0 DRC')
    tab._row('route_floor')['state'] = 'done'         # (so that the bar stands high: 91 of 100)
    heard, tab.set_status = [], lambda text: heard.append(text)
    tab._proc, tab.t_start = type('P', (), {'poll': lambda self: None})(), time.time()
    tab._update_status()
    before = tab.progress_bar.GetValue()
    step('with_bus', 'running', tool='chain', n=9, first_seconds=101.0, result='the whole chain begins once more', steps=[dict(r, tag='with_bus:' + r['tag']) for r in rows[:2]] + [
        {'tag': 'with_bus:bus', 'tool': 'bus', 'what': '', 'why': '', 'optional': False}])
    tab._update_status()
    check('the bar goes back to where the run now is', before > 90 and tab.progress_bar.GetValue() < 30, (before, tab.progress_bar.GetValue()))
    tab._row('route_floor')['state'] = 'pending'
    check('what the second chain means to run stands under its row', [(r['tag'], tab._state_label(r)) for r in tab.rows[3:-1]]
          == [('with_bus:decap', 'optional'), ('with_bus:route', 'pending'), ('with_bus:bus', 'pending')], [(r['tag'], tab._state_label(r)) for r in tab.rows])
    step('with_bus:decap', 'done', 'with_bus', 'decap', seconds=1.0, summary={'moved': 2})
    step('with_bus:bus', 'skipped', tool='bus', reason='x')
    step('with_bus:route', 'running', 'with_bus', n=2)
    step('with_bus:route_p2', 'skipped', 'with_bus', reason='x')
    tab._update_status()
    tab._refresh_list()
    tags = [r['tag'] for r in tab.rows]
    status = heard[-1] if heard else ''
    check('its steps stand under it, beside the first chain\'s of the same names', tags == ['decap', 'route', 'with_bus', 'with_bus:decap', 'with_bus:route', 'with_bus:bus', 'with_bus:route_p2', 'route_floor'], tags)
    check('...set in from it', tab.step_list.GetItemText(4, 1) == '   with_bus:route', tab.step_list.GetItemText(4, 1))
    check('the first chain\'s step keeps its result', tab._row('route')['result'] == '1 open, 0 DRC')
    check('the status says that it is the second chain, how long the first has taken and which step runs', '-- the second chain, with the bus step (the first has taken 1:41): running with_bus:route' in status, status)
    tab._handle_line('KRT_PROGRESS 1/2 the grade')
    check('its row keeps its word while its steps run', tab._row_result(tab._row('with_bus')) == 'the whole chain begins once more', tab._row_result(tab._row('with_bus')))

    print('3. the end')
    step('with_bus:route', 'done', 'with_bus', seconds=90.0, result='0 open, 0 DRC')
    step('with_bus', 'done', tool='chain', seconds=95.0, result='0 open, 0 DRC')
    say('AUTOROUTE_DECISION', {'tag': 'with_bus', 'kept': True, 'why': 'the board of the chain with the bus step ships: fewer nets open'})
    check('its row says what it came to and which board ships', tab._row_result(tab._row('with_bus')) == '0 open, 0 DRC; decision: the board of the chain with the bus step ships: fewer nets open',
          tab._row_result(tab._row('with_bus')))
    step('route_floor', 'running')
    tab._update_status()
    check('where the first chain goes on the status is that one\'s again', '-- running route_floor' in heard[-1], heard[-1])
    step('route_floor', 'skipped', reason='x')
    tab._proc = None
    fd, out = tempfile.mkstemp(suffix='.kicad_pcb')
    with os.fdopen(fd, 'w') as f:
        f.write('(kicad_pcb\n\t(segment (start 0 0))\n)\n')
    plain, buses = ({'open': n, 'open_nets': its, 'drc': 0, 'joins': n, 'vias': v, 'mm': 900, 'seconds': s} for n, its, v, s in ((1, ['A'], 40, 100.0), (0, [], 30, 95.0)))
    summary = {'final_step': 'with_bus/step02_route.kicad_pcb', 'final_tag': 'with_bus:route', 'output': out, 'open': 0, 'open_nets': [], 'drc': 0,
               'chains': {'ships': 'with', 'open': ['A'], 'without': plain, 'with': buses, 'why': 'fewer nets open'}}
    say('AUTOROUTE_SUMMARY', summary)
    check('the step that ships is marked, and only that one', [r['tag'] for r in tab.rows if tab._state_label(r) == 'done, shipped'] == ['with_bus:route'])
    text = tab._final_summary(summary)
    os.remove(out)
    check('the box says what both came to', 'Without the bus step: 1 open, 0 DRC, 40 vias, 900 mm in 100 s. With it: 0 open, 0 DRC, 30 vias, 900 mm in 95 s.' in text, text)
    check('...which ships and why', 'The board of the chain with the bus step ships: fewer nets open.' in text, text)
    check('...and counts the parts moved by that chain alone', 'moved 2.' in text, text)

    print(f'\n{"FAILED: " + str(len(FAILS)) if FAILS else "PASS: the tab and a run of two chains"}')
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
