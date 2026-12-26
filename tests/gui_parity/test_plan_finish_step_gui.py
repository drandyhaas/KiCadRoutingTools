#!/usr/bin/env python3
"""A plan's `finish` step: the chain's last steps (autoroute.py --finish) on the board the plan has routed.

An agent's plan ends with it as the command line's chain ends with `autoroute.py --finish --given BOARD` (the
plan-pcb-routing skill). The plan executor runs it in the Autorouter tab, on a snapshot of the live board, with the board as
it stood when the plan started as the given one, and applies the result with no question asked.

A real headless RoutingDialog and PlanExecutor on kicad_files/splitflap_driver.kicad_pcb: pour GND, route every net, finish.
1. every step of the plan is done, the finish step too;
2. the live board then has the tracks and vias, to the nanometre, and the zones that autoroute.py gives on the command line
   for the same routed board and the same given one;
3. the finish step changed something (tracks straightened or ground poured), so that 2. compares its work.
4. (ipc-migration) every step leaves the pours filled around its own copper: KiCad fills nothing by itself when copper
   comes over IPC, so the step asks it to.

ipc-migration: the live board is the stand-in of fake_ipc_board.py over a copy of the input (a REAL KiCad in the
api-server lane), and the result is brought onto it in one IPC commit (result_apply).

Needs a python with wx + kipy; re-execs into one, exits 77 with a SKIP: reason when there is none.

    python3 tests/gui_parity/test_plan_finish_step_gui.py
"""
import os
import re
import subprocess
import sys
import tempfile
from collections import Counter

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), HERE]
BOARD = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail else ''), flush=True)
    if not ok:
        FAILS.append(name)


def copper(path):
    """(the tracks, the vias, the poured nets by layer) of the board at PATH, in nanometres"""
    from kicad_parser import mm_to_iu as nm, parse_kicad_pcb
    pcb = parse_kicad_pcb(path)
    name = {i: n.name for i, n in pcb.nets.items()}
    ends = lambda s: tuple(sorted(((nm(s.start_x), nm(s.start_y)), (nm(s.end_x), nm(s.end_y)))))        # noqa: E731
    return (Counter((ends(s), nm(s.width), s.layer, name.get(s.net_id)) for s in pcb.segments),
            Counter((nm(v.x), nm(v.y), nm(v.size), nm(v.drill), name.get(v.net_id)) for v in pcb.vias),
            sorted((z.net_name, z.layer) for z in pcb.zones))


def fills(path):
    """the pours of the board at PATH and their fills, as text"""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    return text.count('(filled_polygon'), sorted(re.sub(r'\s+', '', p) for p in text.split('(filled_polygon')[1:])


def main():
    try:
        import kipy                                             # noqa: F401
        import wx                                               # noqa: F401
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print("SKIP: no python with wx + kipy found (this gate drives the plugin)")
        sys.exit(77)
    from copy_board import copy_board
    from headless_plan import run_plan
    tmp = tempfile.mkdtemp(prefix='krt_finish_step_')
    live, given = (os.path.join(tmp, n) for n in ('live.kicad_pcb', 'given.kicad_pcb'))
    copy_board(BOARD, live)
    copy_board(BOARD, given)
    steps = [{'action': 'route_planes', 'assignments': [{'nets': ['GND'], 'layer': 'B.Cu'}]},
             {'action': 'route', 'nets': ['*'], 'params': {}}, {'action': 'finish', 'params': {}}]
    got = run_plan(live, steps, snapshot_dir=tmp, timeout=1800)
    check('1. every step of the plan is done', not got['aborted'] and [s.get('status') for s in got['steps']] == ['done'] * 3,
          [(s.get('action'), s.get('status')) for s in got['steps']])
    routed = os.path.join(tmp, 'step02_route.kicad_pcb')
    out = os.path.join(tmp, 'cli.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), routed, out, '--finish',
                        '--given', given], capture_output=True, text=True)
    if r.returncode or not os.path.isfile(out):
        raise AssertionError(f"BROKEN TEST: the command line's finish failed ({r.returncode})\n{r.stdout[-1500:]}{r.stderr[-1500:]}")
    before, cli, gui = copper(routed), copper(out), copper(live)
    check('2. the live board has the tracks of the command line\'s, to the nanometre', gui[0] == cli[0],
          f'{sum(gui[0].values())} and {sum(cli[0].values())}, {sum((gui[0] - cli[0]).values())} its alone')
    check('2. ...its vias', gui[1] == cli[1], f'{sum(gui[1].values())} and {sum(cli[1].values())}')
    check('2. ...and its pours', gui[2] == cli[2], f'{gui[2]} and {cli[2]}')
    check('3. the step changed the board', cli != before)
    now = [fills(p) for p in got['snapshots']]
    check('4. the pours are filled after each step', len(now) == 3 and all(n for n, _p in now), [n for n, _p in now])
    check('4. ...anew, around what the step laid', len(now) == 3 and now[0][1] != now[1][1] != now[2][1])
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'PASS: the finish step')
    sys.stdout.flush()
    os._exit(1 if FAILS else 0)                                  # (wx may crash as the interpreter tears it down)


if __name__ == '__main__':
    main()
