#!/usr/bin/env python3
"""The route step's plan is asked to give way once more after the rescue (route.py, net_rescue.plan_gives_way with
KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_gives_way_after_rescue.py

A net the plan's routes wall in is asked with the planned routes near its gaps taken off the board, before the rescue
narrows anything, at the run's own grid and sizes, and it is joined whole or left as it was. A net with two gaps, one
of them too narrow for the run's track, was refused there for that one; the rescue then joined it with a narrower
track and no route moved, the pad a planned route walls in was left alone, and the net shipped open. (The rescue's own
exchange moves a planned route too, but never one of a net the bus step routed.)

The board, one copper layer, drawn here. Net N, of a width of its own and left out of the plan by its pads
(KICAD_PLAN_MAX_PADS=2: what the plan does not hold is what gives way to it), has three pads:
N0; NS beyond a wall from edge to edge with one slit in it, too narrow for the run's track and its clearances and wide
enough for a narrower one; NP in a pocket of wall pads open to the south. The two-pad signal B, recorded as a net of
the bus step, has a pad either side of the pocket's mouth: the plan routes it straight across. C is the plan's second
net, clear of all.

1. the control: the plan routes B across the mouth, the first ask refuses N, and the rescue joins NS;
2. the plan is asked again after the rescue: N is joined whole and B planned again round the pocket;
3. the board: N, B and C joined, check_drc clean, and N's way out of the pocket at the run's track or wider.

2 and 3 fail on a tree that asks once: N ships with NP apart.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]
TRACK = CLEAR = 0.15
SLIT = 0.435                                             # (the run's track wants 0.45; one at the fab floor, 0.127 mm, fits)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def pads():
    """[(part, x, y, net, size x, size y)] of the module's text, on a board 20 x 20 mm"""
    top, low = 13.5 - SLIT / 2, 13.5 + SLIT / 2          # the slit's two edges
    return [('N0', 10.0, 13.5, 'N', 0.4, 0.4), ('NP', 10.0, 10.0, 'N', 0.4, 0.4), ('NS', 17.0, 13.5, 'N', 0.4, 0.4),
            ('WU', 14.5, (0.1 + top) / 2, 'W', 0.4, top - 0.1), ('WD', 14.5, (low + 19.9) / 2, 'W', 0.4, 19.9 - low),
            ('PN', 10.0, 9.25, 'W', 2.0, 0.6), ('PE', 10.75, 10.1, 'W', 0.6, 1.0), ('PW', 9.25, 10.1, 'W', 0.6, 1.0),
            ('B1', 7.0, 10.9, 'B', 0.4, 0.4), ('B2', 13.0, 10.9, 'B', 0.4, 0.4),
            ('C1', 3.0, 3.0, 'C', 0.4, 0.4), ('C2', 6.0, 3.0, 'C', 0.4, 0.4)]


def main():
    # (the board writer and the piece reader of the plan's other test, whose own checks run only when it is started)
    src = open(os.path.join(ROOT, 'tests', 'test_plan_many_pads.py'), encoding='utf-8').read()
    lib = {'__name__': 'lib', '__file__': os.path.join(ROOT, 'tests', 'test_plan_many_pads.py')}
    exec(compile(src[:src.index('with tempfile.TemporaryDirectory() as td:')], 'test_plan_many_pads.py', 'exec'), lib)
    with tempfile.TemporaryDirectory() as td:
        b_in, out = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
        lib['write_board'](b_in, pads())
        with open(os.path.join(td, 'in.kicad_pro'), 'w', encoding='utf-8') as f:
            json.dump({'board': {}, 'kicad_routing_tools': {'protected_nets': {'B': 'bus'}}}, f)
        env = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
        env.update(KICAD_PLAN_TOGETHER='1', KICAD_PLAN_MAX_PADS='2')
        r = subprocess.run([sys.executable, tool('route.py'), b_in, out, '--nets', 'N', 'B', 'C', '--layers', 'F.Cu',
                            '--clearance', str(CLEAR), '--track-width', str(TRACK), '--via-size', '0.5', '--via-drill',
                            '0.3', '--grid-step', '0.1', '--power-nets', 'N', '--power-nets-widths', '0.2'], env=env,
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        log = r.stdout + r.stderr
        said = ' | '.join(ln.strip() for ln in log.splitlines() if 'gives way' in ln or 'joined (' in ln)[:900]
        first = log.find('Plan gives way to N: not joined -- 1 of its gaps had a way')
        rescue = log.find('Rescuing N (')
        check('1. the control: the plan routes B, the first ask refuses N for the slit, and the rescue joins NS',
              'Plan: 2 of 2 net(s)' in log and 0 <= first < rescue
              and bool(re.search(r'joined \(3 -> 2 parts\)', log[rescue:])), said or log[-900:])
        again = re.search(r'Plan gives way to N: 1 gap\(s\) joined \(2 -> 1 part\(s\)\); planned again B ', log[max(rescue, 0):])
        check('2. the plan is asked again after the rescue: N is joined whole and B planned again',
              bool(again) and 'Plan gives way, asked again after the rescue: 1 open net(s) asked' in log, said)
        if not os.path.isfile(out):
            check('3. the board', False, log[-600:])
        else:
            pieces = {n: lib['joined_pads'](out, n) for n in 'NBC'}
            d = subprocess.run([sys.executable, tool('check_drc.py'), out, '--clearance', str(CLEAR)],
                               capture_output=True, text=True, encoding='utf-8', errors='replace')
            from kicad_parser import parse_kicad_pcb
            p = lib['quiet'](parse_kicad_pcb, out)
            n = next(i for i, q in p.nets.items() if q.name == 'N')
            mouth = [s.width for s in p.segments if s.net_id == n
                     and min(math.hypot(s.start_x - 10, s.start_y - 10), math.hypot(s.end_x - 10, s.end_y - 10)) < 0.9]
            check('3. the board: N, B and C joined, check_drc clean, N\'s way out of the pocket at the run\'s track '
                  'or wider', all(len(v) == 1 for v in pieces.values()) and d.returncode == 0 and mouth
                  and min(mouth) >= TRACK - 1e-9,
                  f'{pieces}; check_drc exit {d.returncode}; widths at the mouth {sorted(set(mouth))}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
