#!/usr/bin/env python3
"""The plugin's half of tests/test_circuit_record.py: what an agent's run says the parts and nets of the board are is put on the OPEN board's records, where the next
step of the session reads it.

Drives the REAL PlanExecutor on the REAL headless RoutingDialog, on that test's board:

  1. a plan of the AI tab: its circuit step records an antenna and that the board has no crystal, the route step after it runs, and the saved board and its project carry
     both;
  2. a plan that names a part the board has not stops there, nothing routed, and says why;
  3. the Planes tab's Ask AI button: the end of the skill's RESULT line is recorded, the GND via distance and the card edges before it are read as ever, and a line
     without it leaves the record as it is.

Run: python3 tests/gui_parity/test_circuit_record_gui.py
(re-execs into KiCad's bundled python; exits 2 without it, no self-skip)
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests')]
import headless_plan                                             # noqa: E402

ROUTE = {'action': 'route', 'nets': ['N1', 'N2'], 'params': {'track_width': 0.25, 'clearance': 0.2, 'via_size': 0.6, 'via_drill': 0.3}}
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'), flush=True)
    if not cond:
        FAILS.append(what)


def case(which, td):
    import test_circuit_record as T
    from circuit_record import on_record
    kinds = {'antenna': [T.ANTENNA], 'crystal': {'none': 'the chip has its own'}}
    path = T.board(td, which, T.radio())
    if which == 'plan':
        print('1. a plan of the AI tab')
        with contextlib.redirect_stdout(io.StringIO()):
            r = headless_plan.run_plan(path, [{'action': 'circuit', 'kinds': kinds}, ROUTE], timeout=600)
        pcb = T.parse(path)
        got = on_record(pcb, 'antenna'), on_record(pcb, 'crystal')
        ok('both steps done', r['completed'] == 2 and not r['aborted'] and pcb.segments, (r['aborted'], r['log'][-6:]))
        ok('the saved board carries the record', got == ([T.ANTENNA], []) and got[0].by == 'plan-pcb-routing' and got[1].none, got)
    elif which == 'wrong':
        print('2. a part the board has not')
        with contextlib.redirect_stdout(io.StringIO()):
            r = headless_plan.run_plan(path, [{'action': 'circuit', 'kinds': {'antenna': [dict(T.ANTENNA, part='AE1')]}}, ROUTE], timeout=600)
        ok('the plan stops at that step', r['completed'] == 0 and r['aborted'] and not T.parse(path).segments, (r['completed'], r['aborted']))
        ok('... and says why', any("no part 'AE1'" in str(line) for line in r['log']), r['log'][-6:])
    else:
        print('3. the Ask AI button')
        import pcbnew
        import wx  # noqa: F401
        from kicad_parser import build_pcb_data_from_board
        from kicad_routing_plugin.planes_gui import PlanesTab
        live = pcbnew.LoadBoard(path)
        pcbnew.GetBoard = lambda: live
        said, set_to, edges = [], {}, []
        control = lambda name: types.SimpleNamespace(SetValue=lambda v: set_to.update({name: v}))       # noqa: E731
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = build_pcb_data_from_board(live)
        tab = types.SimpleNamespace(board_filename=path, pcb_data=pcb, append_log=said.append, _record_card_edges=edges.append, create_options=types.SimpleNamespace(
            gnd_via_distance=control('distance'), add_gnd_vias_check=control('add')))
        tab._record_circuit = lambda value: PlanesTab._record_circuit(tab, value)
        with contextlib.redirect_stdout(io.StringIO()):
            PlanesTab._apply_gnd_via_recommendation(tab, '2.5;J1=PCIe x4 edge CIRCUIT=' + json.dumps(kinds))
        got = on_record(pcb, 'antenna'), on_record(pcb, 'crystal')
        ok('the distance and the card edge before it are read', set_to == {'distance': 2.5, 'add': True} and edges == ['J1=PCIe x4 edge'], (set_to, edges))
        ok('the rest is on record on the open board, where an engine reads it', got == ([T.ANTENNA], []) and got[0].by == 'find-high-speed-nets', (got, said))
        with contextlib.redirect_stdout(io.StringIO()):
            PlanesTab._apply_gnd_via_recommendation(tab, '3')
        ok('a line that says nothing of it leaves the record as it is', set_to['distance'] == 3 and on_record(pcb, 'antenna') == [T.ANTENNA], (set_to, on_record(pcb, 'antenna')))
    return 1 if FAILS else 0


def main():
    if not headless_plan.have_kicad_python():
        headless_plan.reexec_into_kicad(__file__)
        print('ERROR: no python with pcbnew+wx found; this gate does not self-skip')
        return 2
    if len(sys.argv) > 1:
        with tempfile.TemporaryDirectory() as td:
            code = case(sys.argv[1], td)
        sys.stdout.flush()
        os._exit(code)                  # (a wx.App and a loaded board: nothing of them is torn down here)
    # (a wx.App of its own for each)
    bad = [c for c in ('plan', 'wrong', 'button') if subprocess.run([sys.executable, os.path.abspath(__file__), c]).returncode]
    print('\nPASS' if not bad else f'\nFAILED: {", ".join(bad)}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
