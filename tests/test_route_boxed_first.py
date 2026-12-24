#!/usr/bin/env python3
"""A ball the run's grid has no way out of, routed first at the fine grid (net_rescue.route_boxed_first).

  python3 tests/test_route_boxed_first.py

The board (four copper layers, the one routed F.Cu): U1, a 5 x 5 ball array at a 0.8 mm pitch whose eight balls
round the centre one each have a via of their own in the pad. Two of those vias, a pitch apart, leave 0.35 mm between
them: the board's narrowest track passes, its centre on the line between them, but the run's 0.1 mm grid has no cell
there that the via's keep-out, rounded up to whole cells, leaves open -- so the centre ball's net X has no way out at
the run's grid, at any width. Its other pad, R1, lies 16 mm east. Halfway there stand the two pads of Z, a net a
keep-away rule prices (so the plan leaves it to the router), 1.6 mm apart across X's straight line: the one way Z
joins on F.Cu. Further south a wall of foreign copper crosses the board with ONE gap a single track passes, and Y and
E each have a pad above it and one below.

1. the plan reports X with no way of its own, and one of Y and E on ground the other's route keeps;
2. the net of the two with a way at the run's grid on the board alone is asked at that grid first, among the plan's
   routes: the way it has there the other's planned route took, so that route gives way, and it is routed first at
   the run's grid (the gap passes one track: one of the two is left open either way);
3. X is routed first at the fine grid, before the run lays a route, and joined in the board the run writes;
4. ...necked down only where it must: the floor rungs keep X's width wherever it fits (as a power net is necked), so
   its track out of the pocket is below its width and most of its length keeps it;
5. X's first route crossed Z's join: the join is held clear and X asked again, and Z is joined in the board written;
6. check_drc finds nothing on the board written;
7. with a width of its own in place of the rule Z is in the plan, and X and Z are both joined in the board written.
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool, check as run_check, evidence                  # noqa: E402

BAD = []
N = [0]
TRACK, CLEAR, STEP = 0.15, 0.1, 0.1
PITCH, CX, CY = 0.8, 8.0, 8.0                                             # U1's pitch and centre ball (mm)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path):
    """the board of the module's text, 30 x 24 mm"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    ring = [(dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dx or dy]
    names = ['X', 'Y', 'E', 'Z'] + [f'W{k}' for k in range(len(ring))]
    nid = {n: i + 1 for i, n in enumerate(names)}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'
         ' (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]

    def net(n):
        return f'(net {nid[n]} "{n}")' if n else ''

    def part(ref, x, y, pads):
        """`pads` [(number, dx, dy, shape, w, h, net)]"""
        L.extend([f'\t(footprint "synth:{ref}" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
                  f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
                  f'(effects (font (size 0.5 0.5) (thickness 0.08))))'])
        for num, dx, dy, shape, w, h, n in pads:
            L.append(f'\t\t(pad "{num}" smd {shape} (at {dx:g} {dy:g}) (size {w:g} {h:g}) (layers "F.Cu" "F.Mask") '
                     f'{net(n)} (uuid "{U()}"))')
        L.append('\t)')

    balls = []
    for r in range(5):
        for c in range(5):
            dx, dy = (c - 2) * PITCH, (r - 2) * PITCH
            k = ring.index((c - 2, r - 2)) if (c - 2, r - 2) in ring else None
            n = 'X' if (r, c) == (2, 2) else (f'W{k}' if k is not None else '')
            balls.append((f'{"ABCDE"[r]}{c + 1}', round(dx, 3), round(dy, 3), 'circle', 0.4, 0.4, n))
            if k is not None:
                L.append(f'\t(via (at {CX + dx:g} {CY + dy:g}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") '
                         f'(net {nid[f"W{k}"]}) (uuid "{U()}"))')
    part('U1', CX, CY, balls)
    part('R1', 24, CY, [('1', 0, 0, 'rect', 0.6, 0.6, 'X')])
    part('RZ', 16, CY, [('1', 0, -0.8, 'rect', 0.6, 0.6, 'Z'), ('2', 0, 0.8, 'rect', 0.6, 0.6, 'Z')])
    # (the wall, one gap a single track passes: 0.5 mm, where two need 0.6)
    part('WL', 7.375, 16, [('1', 0, 0, 'rect', 14.75, 0.6, '')])
    part('WR', 22.625, 16, [('1', 0, 0, 'rect', 14.75, 0.6, '')])
    part('Y1', 13, 13, [('1', 0, 0, 'rect', 0.6, 0.6, 'Y')])
    part('Y2', 17, 20, [('1', 0, 0, 'rect', 0.6, 0.6, 'Y')])
    part('E1', 17, 13, [('1', 0, 0, 'rect', 0.6, 0.6, 'E')])
    part('E2', 13, 20, [('1', 0, 0, 'rect', 0.6, 0.6, 'E')])
    for (x1, y1), (x2, y2) in (((0, 0), (30, 0)), ((30, 0), (30, 24)), ((30, 24), (0, 24)), ((0, 24), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def joined(pcb, name):
    import check_connected as cc
    i = {n.name: k for k, n in pcb.nets.items()}[name]
    r = quiet(cc.check_net_connectivity, i, [s for s in pcb.segments if s.net_id == i],
              [v for v in pcb.vias if v.net_id == i], pcb.nets[i].pads, [], pcb_data=pcb)
    return bool(r.get('connected'))


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    b_in, b_out = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
    board(b_in)
    evidence(b_in, 'the test board')
    env = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
    env['KICAD_PLAN_TOGETHER'] = '1'

    def route(to, *of_z):
        """the four nets routed with KICAD_PLAN_TOGETHER=1, Z given the options `of_z` -> the run"""
        return run_check([sys.executable, tool('route.py'), b_in, to, '--nets', 'X', 'Y', 'E', 'Z', '--layers', 'F.Cu',
                          '--clearance', str(CLEAR), '--track-width', str(TRACK), '--via-size', '0.45', '--via-drill',
                          '0.2', '--grid-step', str(STEP), *of_z], accept=True, env=env, timeout=300)
    r = route(b_out, '--keep-away', 'Z:W0:0.3')
    log = r.stdout + r.stderr
    plan = next((ln for ln in log.splitlines() if ln.startswith('Plan: ') and 'routed by a plan' in ln), '')
    shared = [n for n in ('Y', 'E') if f'on ground another route keeps ({n})' in plan]
    check('1. the plan reports X with no way of its own, and one of Y and E on ground the other\'s route keeps',
          'with no way (X)' in plan and len(shared) == 1, plan or '(no plan line)')
    other = ''.join(sorted({'Y', 'E'} - set(shared)))
    asked = (f"1 of 2 net(s) with a way at the run's grid on the board alone, asked at that grid first among the "
             f"plan's routes: {''.join(shared)}")
    check('2. the other, with a way at the run\'s grid on the board alone, is asked at that grid among the plan\'s '
          'routes: the planned route that took its way gives way, and it is routed first at the run\'s grid',
          asked in log and f'planned route(s) giving way ({other})' in log
          and f"Routed first at grid {STEP:g}: {''.join(shared)} (" in log,
          ' | '.join(ln.strip() for ln in log.splitlines() if 'board alone' in ln or 'giving way' in ln
                     or 'Routed first at grid' in ln))
    first, laid = log.find('Routed first at grid 0.025: X ('), log.find('] Routing ')
    out = quiet(parse_kicad_pcb, evidence(b_out, 'the routed board'))
    check('3. X is routed first at the fine grid, before the run lays a route, and joined in the board written',
          0 <= first < laid and joined(out, 'X'), f'routed first at {first}, the first route laid at {laid}')
    xid = {n.name: k for k, n in out.nets.items()}['X']
    xs = [s for s in out.segments if s.net_id == xid]
    mm = lambda segs: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs)  # noqa: E731
    narrow = [s for s in xs if s.width < TRACK - 1e-6]
    pocket = [s for s in narrow if any(math.hypot(x - CX, y - CY) < PITCH
                                       for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))]
    kept = mm([s for s in xs if s.width >= TRACK - 1e-6])
    check('4. ...necked down only where it must: below its width out of the pocket, its width kept for most of its '
          'length', pocket and kept > mm(narrow),
          f'{len(pocket)} narrow track(s) at the pocket; {mm(narrow):.1f} mm below {TRACK}, {kept:.1f} mm at it')
    check('5. X\'s first route crossed Z\'s join: held clear, X asked again, and Z joined in the board written',
          'A join of Z at' in log and 'cut off by the routes found first: held clear, asked again' in log
          and joined(out, 'Z'), next((ln.strip() for ln in log.splitlines() if 'A join of' in ln), '(no such line)'))
    d = run_check([sys.executable, tool('check_drc.py'), b_out, '--clearance', str(CLEAR)], accept=True)
    check('6. check_drc finds nothing on the board written', 'NO DRC VIOLATIONS FOUND' in d.stdout + d.stderr,
          (d.stdout + d.stderr)[-300:])
    b_wide = os.path.join(td, 'wide.kicad_pcb')
    r = route(b_wide, '--power-nets', 'Z', '--power-nets-widths', '0.2')
    plan = next((ln for ln in r.stdout.splitlines() if ln.startswith('Plan: ') and 'routed by a plan' in ln), '')
    wide = quiet(parse_kicad_pcb, evidence(b_wide, 'the board routed with Z a power net'))
    check('7. Z a power net: in the plan, and X and Z joined in the board written',
          ' of 4 net(s)' in plan and joined(wide, 'X') and joined(wide, 'Z'),
          f"X {joined(wide, 'X')}, Z {joined(wide, 'Z')}; {plan or '(no plan line)'}")

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
