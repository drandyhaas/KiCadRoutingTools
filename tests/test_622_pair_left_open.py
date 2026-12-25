#!/usr/bin/env python3
"""A pair the bus's lanes left open is laid as a pair by the chain's pair router, before route.py takes single nets (awx/pair_router.py, route_bus._router_step).

  python3 tests/test_622_pair_left_open.py

1. two nets named as a pair by their ends: laid side by side, by a run of route_diff.py under their own names;
2. two nets with the P and the N inside their names -- a pair the board's project declares by its net class --: the same, under two names of their own, and none
   of those left in the board's files, its project's net classes as they were;
3. no way for the pair: said, and no board left for the step to take;
4. nothing else on the board moved or taken up.
"""
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d_ in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d_))
import pair_router  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def part(ref, x, nets):
    pads = ''.join(f'    (pad "{k + 1}" smd rect (at 0 {0.4 * (2 * k - 1)}) (size 0.8 0.3) (layers "F.Cu") (net {k + 1} "{n}") (uuid "{ref}p{k}"))\n'
                   for k, n in enumerate(nets))
    return (f'  (footprint "P" (layer "F.Cu") (uuid "{ref}") (at {x} 110) (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (uuid "{ref}r"))\n{pads}  )\n')


def board(path, p, n, walled=False):
    other = ''.join(f'  (segment (start {x0} {y0}) (end {x1} {y1}) (width 0.2) (layer "{L}") (net 3) (uuid "w{i}{L}"))\n'
                    for i, (x0, y0, x1, y1) in enumerate(((114, 100.3, 114, 119.7),) if walled else ((102, 103, 126, 103),)) for L in ('F.Cu', 'B.Cu'))
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n  (general (thickness 1.6)) (paper "A4")\n'
                '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                f'  (net 0 "") (net 1 "{p}") (net 2 "{n}") (net 3 "OTHER")\n'
                '  (gr_rect (start 100 100) (end 128 120) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") (uuid "e1"))\n'
                + part('U1', 104, (p, n)) + part('J1', 124, (p, n)) + other + ')\n')
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.15, 'via_diameter': 0.45, 'via_drill': 0.2},
                                                {'name': 'LEGS', 'clearance': 0.12, 'track_width': 0.12, 'via_diameter': 0.45, 'via_drill': 0.2}],
                                    'netclass_patterns': [{'netclass': 'LEGS', 'pattern': 'LANE_*'}]}}, f)
    return path


CALLS = []


def run(argv, log):
    CALLS.append(argv)
    with open(log, 'w') as f:
        subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', argv[0]), *argv[1:]], stdout=f, stderr=subprocess.STDOUT, timeout=150)


def asked(td, p, n, **more):
    inp, out = board(os.path.join(td, 'in.kicad_pcb'), p, n, **more), os.path.join(td, 'out.kicad_pcb')
    CALLS.clear()
    got = pair_router.lay(inp, out, p, n, ['--no-bga-zones', '--layers', 'F.Cu', 'B.Cu', '--layer-costs', '1', '1.5', '--grid-step', '0.1', '--clearance-ceiling', '0.1',
                                           '--track-width', '0.15', '--via-size', '0.45', '--via-drill', '0.2'], [(0.15, 0.15)], td, 'asked', run, {p, n, 'OTHER'})
    if not os.path.isfile(os.path.join(td, 'asked.log')) or 'Traceback' in open(os.path.join(td, 'asked.log')).read():
        raise SystemExit('BROKEN TEST: the pair router did not run')
    return got, inp, out


def side_by_side(path, p, n):
    """how much of net P's copper runs with a track of N beside it, at most 0.35 mm off centre to centre"""
    pcb = parse_kicad_pcb(path)
    seg = {x: [s for s in pcb.segments if pcb.nets[s.net_id].name == x] for x in (p, n)}
    mm = near = 0.0
    for s in seg[p]:
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        k = max(1, int(math.dist(a, b) / 0.1))
        for i in range(k):
            q = [a[j] + (b[j] - a[j]) * (i + 0.5) / k for j in (0, 1)]
            mm += math.dist(a, b) / k
            for t in seg[n]:
                u, v = (t.start_x, t.start_y), (t.end_x, t.end_y)
                L2 = math.dist(u, v) ** 2 or 1.0
                w = max(0.0, min(1.0, sum((q[j] - u[j]) * (v[j] - u[j]) for j in (0, 1)) / L2))
                if t.layer == s.layer and math.dist(q, [u[j] + w * (v[j] - u[j]) for j in (0, 1)]) < 0.35:
                    near += math.dist(a, b) / k
                    break
    others = sorted((round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3), round(s.end_y, 3), s.layer) for s in pcb.segments if pcb.nets[s.net_id].name == 'OTHER')
    return mm, near, others


with tempfile.TemporaryDirectory() as td:
    for k, (p, n) in enumerate((('LANE_P', 'LANE_N'), ('/A/LANE_P_7', '/A/LANE_N_7')), 1):
        got, inp, out = asked(td, p, n)
        check(f'{k}. laid as a pair', got == (0.15, 0.15), got)
        if not got:
            continue
        mm, near, others = side_by_side(out, p, n)
        check(f'{k}. ...its legs side by side on most of the way', mm > 15 and near > 0.7 * mm, (mm, near))
        nets = CALLS[0][CALLS[0].index('--nets') + 1:][:2]
        check(f'{k}. ...asked by ' + ('their own names' if k == 1 else 'two names the pair router reads as a pair'), (nets == [p, n]) == (k == 1), nets)
        check('4. ...the other net as it was', others == side_by_side(inp, p, n)[2], others)
        txt = ''.join(open(out[:-len('.kicad_pcb')] + e).read() for e in ('.kicad_pcb', '.kicad_pro'))
        pat = [json.load(open(f[:-len('.kicad_pcb')] + '.kicad_pro'))['net_settings']['netclass_patterns'] for f in (inp, out)]
        check(f'{k}. ...and the files as they were named', 'LEFT_OPEN' not in txt and pat[0] == pat[1] and p in txt and n in txt, pat)
    got, inp, out = asked(td, 'LANE_P', 'LANE_N', walled=True)
    check('3. no way for the pair: none, and no board', got is None and not os.path.isfile(out), got)

print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
sys.exit(1 if BAD else 0)
