#!/usr/bin/env python3
"""A `.kicad_dru` rule conditioned on a part's courtyard is routed to through
the GUI as through route.py.

The rule is read engine-side (`kicad_dru.install_layer_clearances` ->
`area_clearance`), with no flag and no dialog control, and the courtyard
outlines come from the board file beside the live board, so both fronts must
reach the same copper. Both legs route the synthetic board of
tests/test_dru_courtyard_rule_routing.py (its first scenario: a rule of
clearance 0.3 / track_width 0.3 in one part's courtyard over a class of
0.2 / 0.2) on F.Cu with escalation off: the CLI with route.py, the GUI with
the same step as a plan through the REAL headless dialog and plan executor
(`py_router/run_plan.py`). On both, the two nets must route, the copper
(widths included: 0.3 mm inside the courtyard, 0.2 mm outside) must be the
same, and check_drc must be clean.

Needs KiCad's python (pcbnew + wx); re-execs into it automatically, and
exits 77 when no interpreter on this machine has both.

    python3 tests/gui_parity/test_dru_courtyard_rule_gui.py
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
sys.path.insert(0, os.path.join(REPO, 'tests'))
FAILS = []


def _reexec_into_kicad():
    """Run this gate under KiCad's own python (pcbnew + wx), found the way
    the other gates find it (`kicad_exact_fill.kicad_python_candidates`);
    exit 77 when there is none."""
    from kicad_exact_fill import kicad_python_candidates
    for cand in kicad_python_candidates():
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import pcbnew, wx'],
                          capture_output=True).returncode == 0:
            argv = [cand, os.path.abspath(__file__)] + sys.argv[1:]
            if os.name == 'nt':
                # os.execv re-splits argv on spaces on Windows ("Program Files")
                sys.exit(subprocess.run(argv).returncode)
            os.execv(cand, argv)
    print("SKIP: needs KiCad's python (pcbnew + wx); none found")
    sys.exit(77)


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def run(argv, what, verdict=None):
    """Run a step; BROKEN TEST unless it ran. ``verdict`` ({exit code: the
    line that exit prints}) admits a non-zero exit that IS an answer."""
    r = subprocess.run(argv, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', cwd=REPO, timeout=1800)
    text = (r.stdout or '') + (r.stderr or '')
    answered = r.returncode in (verdict or {}) and verdict[r.returncode] in text
    if (r.returncode != 0 and not answered) or 'Traceback' in text:
        raise AssertionError(f"BROKEN TEST: {what} did not run (exit {r.returncode})\n"
                             f"{text[-1500:]}")
    return text


# check_drc's two answers: clean (exit 0) and violations found (exit 1)
DRC_VERDICT = {0: 'NO DRC VIOLATIONS FOUND', 1: 'DRC VIOLATIONS:'}


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return sorted((pcb.nets[s.net_id].name, s.layer, round(s.start_x, 3), round(s.start_y, 3),
                   round(s.end_x, 3), round(s.end_y, 3), round(s.width, 4))
                  for s in pcb.segments)


def main():
    try:
        import pcbnew  # noqa: F401
        import wx      # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    import test_dru_courtyard_rule_routing as synth
    py = [sys.executable, '-X', 'utf8']
    with tempfile.TemporaryDirectory() as td:
        board = synth.tight_board(td)
        cli_out = os.path.join(td, 'cli.kicad_pcb')
        run(py + [os.path.join(REPO, 'py_router', 'route.py'), board, cli_out,
                  '--nets', 'N', 'M', '--layers', 'F.Cu', '--escalation', 'off'], 'route.py')
        plan = os.path.join(td, 'plan.json')
        with open(plan, 'w', encoding='utf-8') as fh:
            json.dump({'steps': [{'action': 'route',
                                  'params': {'layers': ['F.Cu'], 'escalation': 'off'},
                                  'nets': ['N', 'M']}]}, fh)
        gui_out = os.path.join(td, 'gui.kicad_pcb')
        run(py + [os.path.join(REPO, 'py_router', 'run_plan.py'), board, plan,
                  '-o', gui_out, '--timeout', '1500'], 'run_plan.py')
        cli, gui = copper(cli_out), copper(gui_out)
        print("a courtyard rule: CLI vs the real dialog")
        ok({s[0] for s in cli} == {'N', 'M'},
           f"the CLI routes both nets: {sorted({s[0] for s in cli})}")
        ok({s[0] for s in gui} == {'N', 'M'},
           f"and so does the GUI: {sorted({s[0] for s in gui})}")
        ok(sorted({s[6] for s in cli}) == [0.2, 0.3],
           f"the CLI draws 0.3 mm in the courtyard and 0.2 mm outside: "
           f"{sorted({s[6] for s in cli})}")
        ok(cli == gui, f"with the same copper on both fronts: CLI {cli} GUI {gui}")
        for front, out in (('CLI', cli_out), ('GUI', gui_out)):
            text = run(py + [os.path.join(REPO, 'py_router', 'check_drc.py'), out,
                             '--clearance-margin-mm', '0.0005'], 'check_drc', DRC_VERDICT)
            ok('NO DRC VIOLATIONS FOUND' in text, f"check_drc is clean on the {front} board")
    print()
    if FAILS:
        print(f"FAILED ({len(FAILS)}):")
        for f in FAILS:
            print(f"  - {f}")
        return 1
    print("PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
