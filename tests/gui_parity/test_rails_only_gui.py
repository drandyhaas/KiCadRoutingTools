#!/usr/bin/env python3
"""The finishing step (route.py --rails-only) through the GUI as through route.py.

The board: a power rail on an inner layer beside the mouth of a bay in the ground pour, with a ground via in the bay. At
its full width the rail would close the mouth and take the via off its pour, so it is drawn narrower there
(pour_guard.PourSplitCheck), and wide elsewhere. What it asks is the pour's fill: KiCad's refill of the written file on
the command line, the live board's in the GUI -- one board, so one fill. Neither leg is given a width: both read the
one the board's records hold.

The GUI leg is a plan of one step, `rails_only`, through the REAL headless dialog and plan executor
(`py_router/run_plan.py`). Both boards must hold the same tracks at the same widths, narrow at the mouth and wide away
from it, and every other net's copper as it was.

Needs KiCad's python (pcbnew + wx): launched under any other, it re-execs into KiCad's
(`headless_plan.reexec_into_kicad`), and exits 77 only when there is none.

    python3 tests/gui_parity/test_rails_only_gui.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests')]
THIN, WANT = 0.1, 0.3
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def run(argv, what):
    r = subprocess.run(argv, capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=REPO,
                       timeout=1800)
    text = (r.stdout or '') + (r.stderr or '')
    if r.returncode != 0 or 'Traceback' in text:
        raise AssertionError(f"BROKEN TEST: {what} did not run (exit {r.returncode})\n{text[-1500:]}")
    return text


def board(path):
    from synth import RoutingBoard
    b = RoutingBoard(layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    for ref, x in (('J1', 5), ('U3', 25)):
        b.pad(ref, x, 10, 'RAIL')
        b.via(x, 10, 'RAIL')
    b.seg(5, 10, 25, 10, 'RAIL', w=THIN, layer='In1.Cu')
    b.pad('U1', 10, 11.5, 'GND')
    b.pad('U2', 28, 13, 'GND')
    for x, y in ((10, 11.5), (28, 13)):
        b.via(x, y, 'GND')
    b.seg(8, 13, 13, 13, 'WALL', w=THIN, layer='In1.Cu')
    b.seg(13, 13, 13, 10.55, 'WALL', w=THIN, layer='In1.Cu')
    b.items.append('  (zone (net %d) (net_name "GND") (layer "In1.Cu") (uuid "11111111-0000-4000-8000-000000000001") '
                   '(hatch edge 0.5)\n    (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
                   '    (polygon (pts (xy 9.4 9.9) (xy 30 9.9) (xy 30 20) (xy 9.4 20))))' % b.net('GND'))
    # (KiCad's own layer numbers: it opens this board)
    text = re.sub(r'\(layers \(0 "F.Cu".*?\)\)\n', '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) '
                  '(2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n', b.text(), count=1)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': 0.1, 'min_track_width': 0.1, 'min_copper_edge_clearance': 0.2}}},
            'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1,
                                          'via_diameter': 0.5, 'via_drill': 0.3}]},
            'kicad_routing_tools': {'power_widths': {'RAIL': WANT}}}, f)


def tracks(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return sorted((pcb.nets[s.net_id].name, s.layer, *sorted(((round(s.start_x, 3), round(s.start_y, 3)),
                                                              (round(s.end_x, 3), round(s.end_y, 3)))),
                   round(s.width, 4)) for s in pcb.segments)


def main():
    try:
        import pcbnew  # noqa: F401
        import wx      # noqa: F401
    except Exception as e:                                     # noqa: BLE001
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f"SKIP: needs KiCad's python (pcbnew + wx), and none was found: {e}")
        return 77
    py = [sys.executable, '-X', 'utf8']
    with tempfile.TemporaryDirectory() as td:
        src, cli, gui, plan = (os.path.join(td, n) for n in ('in.kicad_pcb', 'cli.kicad_pcb', 'gui.kicad_pcb', 'p.json'))
        board(src)
        said = run(py + [os.path.join(REPO, 'py_router', 'route.py'), src, cli, '--rails-only'], 'route.py')
        with open(plan, 'w', encoding='utf-8') as f:
            json.dump({'steps': [{'action': 'route', 'params': {'rails_only': True}, 'nets': ['*']}]}, f)
        run(py + [os.path.join(REPO, 'py_router', 'run_plan.py'), src, plan, '-o', gui, '--timeout', '1500'],
            'run_plan.py')
        was, c, g = tracks(src), tracks(cli), tracks(gui)
        print("one rail beside the mouth of a bay in the ground pour, CLI vs the real dialog")
        rail = [t for t in c if t[0] == 'RAIL']
        mouth = [t[4] for t in rail if t[2][0] <= 13.0 <= t[3][0]]
        away = [t[4] for t in rail if t[2][0] == 5.0 or t[3][0] == 25.0]
        ok(mouth and max(mouth) < WANT and 'held narrower' in said, f"the CLI: {mouth} mm at the mouth")
        ok(away and min(away) == WANT, f"and {away} mm away from it")
        ok(c == g, f"the GUI draws the same: {g}")
        ok([t for t in c if t[0] != 'RAIL'] == [t for t in was if t[0] != 'RAIL'], "no other net's copper is touched")
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
