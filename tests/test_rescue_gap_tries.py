#!/usr/bin/env python3
"""A power net in many parts, all of them joined by one rescue in a run that plans its nets together (net_rescue._gap_tries,
rescue_failed_nets).

  python3 tests/test_rescue_gap_tries.py

The board (four copper layers, the one routed F.Cu): a supply net P with four pads in open ground on the west, which the
run joins, and ten more in a row to the east, each the centre pad of a 3 x 3 array at a 0.8 mm pitch whose eight other
pads carry no net. Between two of those the board's narrowest track passes only with its centre near the line between
them, and the arrays stand half a cell off the run's 0.1 mm grid, which has no cell there: the run leaves P in eleven
parts, and the rescue's finer grid joins them, one join a try. (The net is the run's only one: the plan is made of two at least, and there is none.)

Off (KICAD_PLAN_TOGETHER=0, the control: a run without the plan):
1. the run leaves P in eleven parts and the rescue takes it up;
2. every try joins a part, and the rescue stops after RESCUE_MAX_EDGES_PER_NET of them with P still in pieces.
On:
3. the run leaves P in eleven parts and the rescue takes it up;
4. every try of the rescue joins a part: where it stops, it stops for want of tries, not of a way;
5. the rescue joins all eleven parts: the tries a net is given come from its own count of parts (ten joins wanted
   here), not the fixed bound;
6. P is joined in the board written.
"""
import contextlib
import io
import os
import re
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool, check as run_check, evidence                  # noqa: E402

BAD = []
N = [0]
PITCH, POCKETS = 0.8, 10


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path):
    """the board of the module's text, 42 x 24 mm"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'
         ' (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "P")']

    def part(ref, x, y, pads):
        """`pads` [(number, dx, dy, shape, size, on P)]"""
        L.extend([f'\t(footprint "synth:{ref}" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
                  f'\t\t(property "Reference" "{ref}" (at 0 -1.6 0) (layer "F.SilkS") (uuid "{U()}") '
                  f'(effects (font (size 0.5 0.5) (thickness 0.08))))'])
        for num, dx, dy, shape, size, on_p in pads:
            net = '(net 1 "P") ' if on_p else ''
            L.append(f'\t\t(pad "{num}" smd {shape} (at {dx:g} {dy:g}) (size {size:g} {size:g}) '
                     f'(layers "F.Cu" "F.Mask") {net}(uuid "{U()}"))')
        L.append('\t)')

    for k, y in enumerate((6, 10, 14, 18)):
        part(f'C{k + 1}', 4, y, [('1', 0, 0, 'rect', 0.6, True)])
    for k in range(POCKETS):
        balls = []
        for r in range(3):
            for c in range(3):
                centre = (r, c) == (1, 1)
                balls.append((f'{"ABC"[r]}{c + 1}', round((c - 1) * PITCH, 3), round((r - 1) * PITCH, 3), 'circle',
                              0.4 if centre else 0.45, centre))
        part(f'U{k + 1}', 8.05 + 3 * k, 12.05, balls)
    for (x1, y1), (x2, y2) in (((0, 0), (42, 0)), ((42, 0), (42, 24)), ((42, 24), (0, 24)), ((0, 24), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def rescue(td, arm, on):
    """route.py over the board, the setting ON or not -> (the rescue's lines for P, the routed board)"""
    b_in, b_out = os.path.join(td, f'in_{arm}.kicad_pcb'), os.path.join(td, f'out_{arm}.kicad_pcb')
    board(b_in)
    evidence(b_in, 'the test board')
    env = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
    env['KICAD_PLAN_TOGETHER'] = str(int(on))
    r = run_check([sys.executable, tool('route.py'), b_in, b_out, '--nets', 'P', '--layers', 'F.Cu',
                   '--clearance', '0.1', '--track-width', '0.15', '--grid-step', '0.1',
                   '--power-nets', 'P', '--power-nets-widths', '0.2'], accept=True, env=env, timeout=300)
    log = (r.stdout + r.stderr).splitlines()
    head = next((i for i, ln in enumerate(log) if ln.strip().startswith('Rescuing P (')), None)
    block = []
    for ln in log[head + 1:] if head is not None else []:
        if ln.strip().startswith('Rescuing ') or ln.startswith('Rescue pass'):
            break
        block.append(ln)
    return (log[head].strip() if head is not None else None), block, b_out


def tries_of(block):
    tries = [ln for ln in block if re.match(r'\s+gap \d+/\d+ ', ln)]
    return tries, [ln for ln in tries if ': joined (' in ln]


def outcome(block):
    return next((ln.strip() for ln in block if 'fully reconnected' in ln or 'improved (' in ln), '(no outcome line)')


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    import check_connected as cc
    import routing_defaults as defaults

    first, block, _ = rescue(td, 'off', False)
    check('1. off: the run leaves P in eleven parts and the rescue takes it up',
          first is not None and f' {POCKETS + 1} disconnected parts)' in first, first or '(no rescue of P)')
    tries, joins = tries_of(block)
    check(f'2. off: every try joins a part and the rescue stops after {defaults.RESCUE_MAX_EDGES_PER_NET} with P '
          f'still in pieces',
          len(tries) == defaults.RESCUE_MAX_EDGES_PER_NET and len(joins) == len(tries)
          and 'fully reconnected' not in outcome(block),
          f'{len(tries)} tries, {len(joins)} joins, {outcome(block)}')

    first, block, b_out = rescue(td, 'on', True)
    check('3. on: the run leaves P in eleven parts and the rescue takes it up',
          first is not None and f' {POCKETS + 1} disconnected parts)' in first, first or '(no rescue of P)')
    tries, joins = tries_of(block)
    check('4. on: every try of the rescue joins a part', tries and len(joins) == len(tries),
          f'{len(tries)} tries, {len(joins)} joins')
    check('5. on: the rescue joins all eleven parts', f'fully reconnected ({POCKETS + 1} -> 1 parts' in outcome(block),
          outcome(block))
    out = quiet(parse_kicad_pcb, evidence(b_out, 'the routed board'))
    pid = {n.name: k for k, n in out.nets.items()}['P']
    res = quiet(cc.check_net_connectivity, pid, [s for s in out.segments if s.net_id == pid],
                [v for v in out.vias if v.net_id == pid], out.nets[pid].pads, [], pcb_data=out)
    check('6. on: P is joined in the board written', bool(res.get('connected')),
          f"{len(res.get('disconnected_pads') or [])} pad(s) apart")

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
