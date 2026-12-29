#!/usr/bin/env python3
"""A pad's own clearance replaces its net class's in the passes that move tracks after the router, below the class as well (from #2285).

  python3 tests/test_movers_pad_own_clearance.py

KiCad reads a pad's (clearance ...) instead of its net class's, whether it is larger or smaller (design_rules.override_clearance; the
router has done so since). The smoothing and the last look (pull_straight.py) ask _seg_foreign_pad_dist and _pt_foreign_pad_dist, which
took the larger of the two, so a track was held off a fine-pitch pad at its class's clearance though the pad asks less.

The board: net A in Default (0.1 mm) runs from A1 to A2 and bumps round the pad P of net B, whose class Wide asks 0.2 mm. Straight, A
passes 0.12 mm from P. Asked of kicad-cli 10.0.8: with P at (clearance 0.1) the straight track is clean; without, it is 0.08 mm short.

1. the distance helpers, for a track along the straight way: with P's 0.1 the way clears it, without it does not;
2. the last look pulls the bump straight where P asks 0.1, and leaves it where P asks its class's 0.2;
3. check_drc finds nothing on the straightened board.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


HEAD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user))
(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B")
'''
TAIL = '(gr_rect (start 0 0) (end 40 20) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))\n'
Y = 10.5 + 0.12 + 0.1               # the straight track's middle: 0.12 mm from P's edge
BUMP = [(10, Y), (17, Y), (17.5, Y + 0.5), (22.5, Y + 0.5), (23, Y), (30, Y)]


def fp(ref, x, y, net, name, size='0.6 0.6', more=''):
    return (f'(footprint "t:{ref}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n'
            f' (pad "1" smd rect (at 0 0) (size {size}) (layers "F.Cu" "F.Mask") (net {net} "{name}"){more}))\n')


def board(td, name, own):
    body = fp('A1', 10, Y, 1, 'A') + fp('A2', 30, Y, 1, 'A') + fp('P', 20, 10, 2, 'B', '1 1', f' (clearance {own})' if own else '')
    body += fp('Q', 20, 3, 2, 'B') + '(segment (start 20 10) (end 20 3) (width 0.2) (layer "F.Cu") (net 2))\n'
    body += ''.join(f'(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.2) (layer "F.Cu") (net 1))\n' for a, b in zip(BUMP, BUMP[1:]))
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(HEAD + body + TAIL)
    classes = [dict(name='Default', clearance=0.1, track_width=0.2, via_diameter=0.6, via_drill=0.3, priority=2147483647),
               dict(name='Wide', clearance=0.2, track_width=0.2, via_diameter=0.6, via_drill=0.3, priority=0)]
    with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1}}},
                   'net_settings': {'classes': classes, 'netclass_patterns': [{'netclass': 'Wide', 'pattern': 'B'}]}, 'meta': {'version': 3}}, f)
    return path


with tempfile.TemporaryDirectory(prefix='pad_own_clr_') as td:
    import pull_straight as PS
    from single_ended_routing import _pt_foreign_pad_dist, _seg_foreign_pad_dist
    for own, word in ((0.1, "P's own 0.1"), (None, "P's class's 0.2")):
        path = board(td, 'own' if own else 'class', own)
        pcb = parse_kicad_pcb(path)
        cfg = PS.rules_of(pcb, path)
        ask = dict(base_clearance=0.1, net_clearances=cfg.net_clearances, config=cfg)
        seg = _seg_foreign_pad_dist(pcb, 1, 10.5, Y, 29.5, Y, 'F.Cu', **ask)
        pt = _pt_foreign_pad_dist(pcb, 1, 20, Y, 'F.Cu', **ask)
        want = 0.12 + 0.1 - (0.0 if own else 0.1)          # (the gap to the track's middle, less what the pad asks over 0.1)
        check(f'1. {word}: the straight way is {want:.2f} mm off, by both helpers', abs(seg - want) < 1e-6 and abs(pt - want) < 1e-6, f'{seg} {pt}')

        out = path[:-10] + '_out.kicad_pcb'
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), path, out], capture_output=True, text=True, encoding='utf-8', errors='replace')
        if r.returncode or 'Traceback' in r.stderr:
            raise AssertionError(f'BROKEN TEST: pull_straight.py ({r.returncode})\n{r.stdout[-800:]}{r.stderr[-1500:]}')
        a = [((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))) for s in parse_kicad_pcb(out).segments if s.net_id == 1]
        straight = len(a) == 1 and all(abs(p[1] - Y) < 1e-6 for p in a[0])
        check(f"2. {word}: the bump is {'pulled straight' if own else 'left round P'}", straight == bool(own), str(a))

        j = out[:-10] + '.json'
        subprocess.run([sys.executable, '-X', 'utf8', tool('check_drc.py'), out, '--clearance-margin', '0', '--quiet', '--json', j], capture_output=True)
        with open(j, encoding='utf-8') as f:
            found = [v['type'] for v in json.load(f).get('items', [])]
        check(f'3. {word}: check_drc finds nothing after it', not found, str(found))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
