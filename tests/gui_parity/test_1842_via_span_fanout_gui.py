#!/usr/bin/env python3
"""#1842: a via span fans a BGA out the same through the GUI as through
bga_fanout.py.

The fan-out tab reads the route tab's Via Span controls and hands them to the
same engine `bga_fanout.py --via-span` calls. Both legs fan out U1 of
tests/fixtures/1842/bga_under (see tests/test_1842_via_span_fanout.py) with
via span F.Cu-In1.Cu at the board's clearance and track width: the CLI with
bga_fanout.py, the GUI with the same step as a plan through the REAL headless
dialog and plan executor (`py_router/run_plan.py`). They must agree on: the
vias (count, type, layer pair, size, drill), the layers the tracks are on,
how many nets got copper, and the output project's via and drilled-hole
minimums, which must be the board's own. (Main's gate adds a third leg that
reads those minimums off the LIVE board; see the last paragraph for why this
branch has none.)

ipc-migration: the dialog reaches the board through kicad_ipc_adapter, and
run_plan.py (headless_plan) points it at tests/gui_parity/fake_ipc_board (the
board FILE, commits flushed back), so the GUI leg needs wx + kipy, not pcbnew.
Main's gate skipped unless launched under KiCad's python; here it re-execs
into a python with wx + kipy (headless_plan.reexec_into_kicad, the one
run_plan.py uses), and exits 77 only when there is none.

ipc-migration: the project-minimums checks bind HERE. This front's writeback
is the sibling .kicad_pro itself (apply_drc_settings_fix), so the GUI leg's
project is what the tab wrote. On main the tab writes the LIVE board's design
settings, which a headless pcbnew SaveBoard does not write to the .kicad_pro,
so there those two checks read the copied input project (measured: main's tab
lowers the live via floors 0.4 -> 0.25 and 0.15 -> 0.1 under the span, and its
gate passes). The fanout tab now leaves the via floors alone under a micro
span, as both fanout mains do (`_micro_span`). Main's live-board leg reads
pcbnew's live design settings, which kipy does not expose and this front
never writes, so the project check above is this branch's whole coverage.

    python3 tests/gui_parity/test_1842_via_span_fanout_gui.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
BOARD = os.path.join(REPO, 'tests', 'fixtures', '1842', 'bga_under.kicad_pcb')
KEYS = ('min_via_diameter', 'min_through_hole_diameter', 'min_microvia_diameter',
        'min_microvia_drill', 'min_via_annular_width', 'min_hole_clearance')
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def run(argv, what):
    r = subprocess.run(argv, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', cwd=REPO, timeout=1800)
    text = (r.stdout or '') + (r.stderr or '')
    if r.returncode != 0 or 'Traceback' in text:
        raise AssertionError(f"BROKEN TEST: {what} did not run (exit {r.returncode})\n"
                             f"{text[-1500:]}")
    return text


def _read(path):
    try:
        with open(path, encoding='utf-8') as fh:
            return fh.read()
    except OSError:
        return None


def facts(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    with open(os.path.splitext(path)[0] + '.kicad_pro', encoding='utf-8') as fh:
        rules = json.load(fh)['board']['design_settings']['rules']
    vias = sorted({(v.via_type, tuple(v.layers), round(v.size, 4), round(v.drill, 4))
                   for v in pcb.vias})
    return {'vias': len(pcb.vias), 'kinds': vias,
            'layers': sorted({s.layer for s in pcb.segments}),
            'nets': len({s.net_id for s in pcb.segments}),
            'rules': {k: rules.get(k) for k in KEYS},
            # #1842: the micro vias' own rule (fix_kicad_drc_settings.MICRO_VIA_RULE)
            'dru': _read(os.path.splitext(path)[0] + '.kicad_dru')}


def main():
    import headless_plan
    if not headless_plan.have_kicad_python():
        headless_plan.reexec_into_kicad(__file__)
        print(f"SKIP: needs a python with wx + kipy ({headless_plan.PLUGIN_IMPORTS})")
        return 77
    py = [sys.executable, '-X', 'utf8']
    with tempfile.TemporaryDirectory() as td:
        board = os.path.join(td, 'in.kicad_pcb')
        run(py + [os.path.join(REPO, 'py_router', 'copy_board.py'), BOARD, board],
            'copy_board')
        with open(os.path.splitext(BOARD)[0] + '.kicad_pro', encoding='utf-8') as fh:
            own = json.load(fh)['board']['design_settings']['rules']

        cli_out = os.path.join(td, 'cli.kicad_pcb')
        cli_log = run(py + [os.path.join(REPO, 'py_router', 'bga_fanout.py'), board,
                            '-o', cli_out, '--component', 'U1', '--clearance', '0.1',
                            '--track-width', '0.1', '--via-span', 'F.Cu', 'In1.Cu'],
                      'bga_fanout.py')
        plan = os.path.join(td, 'plan.json')
        with open(plan, 'w', encoding='utf-8') as fh:
            json.dump({'steps': [{'action': 'fanout', 'component': 'U1',
                                  'params': {'via_span': ['F.Cu', 'In1.Cu'],
                                             'clearance': 0.1, 'track_width': 0.1}}]}, fh)
        gui_out = os.path.join(td, 'gui.kicad_pcb')
        gui_log = run(py + [os.path.join(REPO, 'py_router', 'run_plan.py'), board, plan,
                            '-o', gui_out, '--timeout', '1500'], 'run_plan.py')

        cli, gui = facts(cli_out), facts(gui_out)
        print("fan-out with via span F.Cu-In1.Cu, CLI vs the real dialog")
        ok('Via span (#1842): micro vias F.Cu-In1.Cu' in cli_log
           and 'Via span (#1842): micro vias F.Cu-In1.Cu' in gui_log,
           "both runs resolve the span")
        ok(cli['kinds'] == gui['kinds'] == [('micro', ('F.Cu', 'In1.Cu'), 0.25, 0.1)],
           f"the vias are the same kind: CLI {cli['kinds']} GUI {gui['kinds']}")
        ok(12 <= cli['vias'] == gui['vias'] <= 16,
           f"the same number of vias: CLI {cli['vias']} GUI {gui['vias']}")
        ok(cli['layers'] == gui['layers'] == ['F.Cu', 'In1.Cu'],
           f"copper on the span only: CLI {cli['layers']} GUI {gui['layers']}")
        ok(cli['nets'] == gui['nets'] == 36,
           f"every ball escaped on both: CLI {cli['nets']} GUI {gui['nets']} nets with copper")
        ok(cli['rules'] == gui['rules'], f"the same project minimums: {gui['rules']}")
        ok(cli['dru'] is not None and cli['dru'] == gui['dru']
           and "(condition \"A.Via_Type == 'Micro'\")" in cli['dru'],
           f"the same micro via rule in the rules file (#1842): CLI {cli['dru']!r} "
           f"GUI {gui['dru']!r}")
        kept = ('min_via_diameter', 'min_through_hole_diameter', 'min_microvia_diameter',
                'min_microvia_drill', 'min_via_annular_width', 'min_hole_clearance')
        ok(all(gui['rules'][k] == own.get(k) for k in kept),
           "and the board's own via and drilled-hole minimums are kept")
        # ipc-migration: main's third leg (the plan run in process, the
        # minimums read off pcbnew.GetBoard()'s live design settings) has no
        # IPC twin -- kipy exposes no live design settings and this front
        # never writes any. Its writeback IS the project file, which the
        # `kept` check just above reads, so that check covers the leg here.
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
