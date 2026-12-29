#!/usr/bin/env python3
"""The plugin's half of tests/test_card_edges_on_record.py: the parts that a
skill's run names as a card's edge are put on the OPEN board's records, and
the next step of the session keeps vias out of their fingers.

Drives the REAL PlanExecutor on the REAL headless RoutingDialog, on that
test's board (four fingers drawn with plain pads at the bottom edge, one net
that needs a via under them):

  1. a plan of the AI tab: its card_edges step records J1, the route step after
     it joins both nets with no copper in the strip, and the saved board and its
     project carry the record; without that step the same plan lays a via there
     (what is measured);
  2. a plan that names a part the board has not stops there, nothing routed;
  3. the Planes tab's Ask AI button: the end of the skill's RESULT line is
     recorded and the GND via distance before it is read.

Run: python3 tests/gui_parity/test_card_edges_gui.py
(re-execs into KiCad's bundled python; exits 2 without it, no self-skip)
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests')]
import headless_plan                                             # noqa: E402

ROUTE = {'action': 'route', 'nets': ['SIG', 'N2'], 'params': {'track_width': 0.25, 'clearance': 0.2, 'via_size': 0.6, 'via_drill': 0.3}}
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'), flush=True)
    if not cond:
        FAILS.append(what)


def plan(td, name, *steps):
    """(what the plan came to, the board it saved)"""
    import test_card_edges_on_record as T
    path = T.board(td, name)
    with contextlib.redirect_stdout(io.StringIO()):
        return headless_plan.run_plan(path, [*steps], timeout=600), path


def in_the_strip(path):
    """the copper in the strip of J1's fingers, whether or not the board says that they are an edge's"""
    import test_card_edges_on_record as T
    from card_edges import recorded, save_card_edges
    said = recorded(T.edge.parse(path))
    if not said:
        with contextlib.redirect_stdout(io.StringIO()):
            save_card_edges(path, {'J1': T.WHY})
    return said, T.in_the_strip(path)


def case(which, td):
    import test_card_edges_on_record as T
    record = {'action': 'card_edges', 'parts': {'J1': T.WHY}}
    if which == 'plan':
        print('1. a plan of the AI tab')
        r, path = plan(td, 'plan', record, ROUTE)
        said, there = in_the_strip(path)
        ok('both steps done', r['completed'] == 2 and not r['aborted'], (r['aborted'], r['log'][-6:]))
        ok('the saved board carries the record', set(said) == {'J1'}, said)
        ok('no copper in the strip', there == [], there)
    elif which == 'without':
        r, path = plan(td, 'without', ROUTE)
        said, there = in_the_strip(path)
        ok('without the step: no record, and a via in the strip', r['completed'] == 1 and not said and 'via' in {k for k, _n in there}, (said, there, r['log'][-6:]))
    elif which == 'wrong':
        print('2. a part the board has not')
        r, path = plan(td, 'wrong', dict(record, parts={'J9': T.WHY}), ROUTE)
        ok('the plan stops at that step', r['completed'] == 0 and r['aborted'] and not T.edge.parse(path).segments, (r['completed'], r['aborted']))
        ok('... and says why', any("no part 'J9'" in str(line) for line in r['log']), r['log'][-6:])
    else:
        print('3. the Ask AI button')
        import pcbnew
        import wx  # noqa: F401
        from card_edges import recorded
        from kicad_parser import build_pcb_data_from_board
        from kicad_routing_plugin.planes_gui import PlanesTab
        path = T.board(td, 'button')
        live = pcbnew.LoadBoard(path)
        pcbnew.GetBoard = lambda: live
        said, set_to = [], {}
        control = lambda name: types.SimpleNamespace(SetValue=lambda v: set_to.update({name: v}))       # noqa: E731
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = build_pcb_data_from_board(live)
        tab = types.SimpleNamespace(board_filename=path, pcb_data=pcb, append_log=said.append, create_options=types.SimpleNamespace(
            gnd_via_distance=control('distance'), add_gnd_vias_check=control('add')))
        tab._record_card_edges = lambda text: PlanesTab._record_card_edges(tab, text)
        tab._record_circuit = lambda value: PlanesTab._record_circuit(tab, value)
        with contextlib.redirect_stdout(io.StringIO()):
            PlanesTab._apply_gnd_via_recommendation(tab, '2.5;J1=20-pin module edge')
        ok('the distance is read', set_to == {'distance': 2.5, 'add': True}, set_to)
        ok('the part is on record on the open board, where an engine reads it', set(recorded(pcb)) == {'J1'}, (recorded(pcb), said))
        with contextlib.redirect_stdout(io.StringIO()):
            PlanesTab._apply_gnd_via_recommendation(tab, '3')
        ok('a line that names no part leaves the record as it is', set_to['distance'] == 3 and set(recorded(pcb)) == {'J1'}, (set_to, recorded(pcb)))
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
    bad = [c for c in ('plan', 'without', 'wrong', 'button') if subprocess.run([sys.executable, os.path.abspath(__file__), c]).returncode]
    print('\nPASS' if not bad else f'\nFAILED: {", ".join(bad)}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
