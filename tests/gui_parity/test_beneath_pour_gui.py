#!/usr/bin/env python3
"""A plane poured BENEATH the pours already there (route_planes.py --beneath) comes out alike on both fronts.

KiCad knows no fill priority below 0, so the CLI's writer raises every pour the file has, and the Planes tab every pour of
the live board (planes_gui.raise_live_pours). One small board with two overlapping pours on the target layer, one on the
other and a teardrop area; the plan step through the real dialog and executor against route_planes.py: the same
(net, layer, priority) of every pour, the new one at 0 under the others, their order as it was.

Needs KiCad python (wx + pcbnew); re-execs into it, and does NOT self-skip without it (exit 2).

    python3 tests/gui_parity/test_beneath_pour_gui.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_1698_plane_step_leaves import ARM_WALL_S, BOARD, KICAD_PYTHONS, REPO  # noqa: E402

PARAMS = {'via_size': 0.6, 'via_drill': 0.3, 'beneath': ['B.Cu']}


def zone(net, layer, side, priority, extra=''):
    return (f'  (zone (net {1 if net == "GND" else 2}) (net_name "{net}") (layer "{layer}") (uuid "{side:08d}-0000-4000-8000-000000000000")\n'
            f'    (hatch edge 0.5) {f"(priority {priority})" if priority else ""} {extra}\n'
            f'    (connect_pads (clearance 0.2)) (min_thickness 0.25) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))\n'
            f'    (polygon (pts (xy 1 1) (xy {side} 1) (xy {side} {side}) (xy 1 {side}))))\n')


def stage(d):
    path = os.path.join(d, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(BOARD.rstrip()[:-1] + zone('HV', 'B.Cu', 28, 0) + zone('HV', 'B.Cu', 12, 3) + zone('HV', 'F.Cu', 20, 0)
                + zone('HV', 'F.Cu', 6, 30001, '(attr (teardrop (type padvia)))') + ')\n')
    return path


def arm(board_path, out_path):
    """Child process: the step through the real dialog; the live board's pours to OUT_PATH"""
    import pcbnew
    for p in (REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'py_tools')):
        sys.path.insert(0, p)
    from headless_plan import run_plan
    got = {}

    def on_status(index, status):
        if status == 'done':
            board = pcbnew.GetBoard()
            got['pours'] = [[z.GetNetname(), board.GetLayerName(z.GetLayer()), z.GetAssignedPriority()] for z in board.Zones()]
    res = run_plan(board_path, [{'action': 'route_planes', 'params': PARAMS, 'assignments': [{'nets': ['GND'], 'layer': 'B.Cu'}]}],
                   on_status=on_status, quiet=True, timeout=ARM_WALL_S - 30)
    got['completed'] = res['completed']
    with open(out_path, 'w', encoding='utf-8') as f:
        json.dump(got, f)
    sys.stdout.flush()
    os._exit(0)     # the arm's verdict is on disk; no wx teardown to wait for


def main():
    if len(sys.argv) == 4 and sys.argv[1] == '--arm':
        return arm(sys.argv[2], sys.argv[3])
    try:
        import wx  # noqa: F401
        import pcbnew  # noqa: F401
    except ImportError:
        for cand in KICAD_PYTHONS:
            if cand != sys.executable and os.path.exists(cand) and subprocess.run(
                    [cand, '-c', 'import pcbnew, wx'], capture_output=True).returncode == 0:
                return subprocess.run([cand, os.path.abspath(__file__)]).returncode
        print('ERROR: no python with pcbnew + wx found; this gate does not self-skip.')
        return 2
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory(prefix='beneath_') as d:
        board, cli, gui = stage(d), os.path.join(d, 'cli.kicad_pcb'), os.path.join(d, 'gui.json')
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route_planes.py'), board, cli, '--nets', 'GND',
                            '--plane-layers', 'B.Cu', '--via-size', '0.6', '--via-drill', '0.3', '--beneath', 'B.Cu'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=REPO, timeout=ARM_WALL_S)
        if r.returncode or not os.path.exists(cli):
            print(r.stdout[-1500:] + r.stderr[-1500:])
            return 1
        with contextlib.redirect_stdout(io.StringIO()):
            want = sorted([z.net_name, z.layer, z.priority] for z in parse_kicad_pcb(cli).zones)
        r = subprocess.run([sys.executable, os.path.abspath(__file__), '--arm', board, gui], capture_output=True, text=True,
                           errors='replace', timeout=ARM_WALL_S, cwd=REPO)
        if not os.path.exists(gui):
            print(r.stdout[-1500:] + r.stderr[-1500:])
            return 1
        with open(gui, encoding='utf-8') as f:
            got = json.load(f)
    rule = [['GND', 'B.Cu', 0], ['HV', 'B.Cu', 1], ['HV', 'B.Cu', 4], ['HV', 'F.Cu', 1], ['HV', 'F.Cu', 30001]]
    ok = want == rule and sorted(got.get('pours') or []) == want and got.get('completed') == 1
    print(('PASS' if ok else 'FAIL') + f': the CLI {want}, the Planes tab {sorted(got.get("pours") or [])}, asked {rule}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
