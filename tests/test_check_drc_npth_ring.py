#!/usr/bin/env python3
"""check_drc grades the copper ring round an unplated hole as copper, and a bare hole as a hole (follows #2304).

  python3 tests/test_check_drc_npth_ring.py

`_pad_has_no_copper` took every np_thru_hole pad for a bare hole, so a track, a via or a pad of another net could stand inside the
clearance of a ring round an unplated hole and check_drc said nothing. KiCad reports it as a clearance error. #2304 gave the router
`pad_is_bare_hole`: a land no wider than its drill is a bare hole, a wider one is copper. check_drc now asks the same.

Each board has an unplated hole H1 (drill 0.6 mm) in a net class of 0.15 mm, a hole clearance of 0.25 mm, and copper of another net
at a set gap. What kicad-cli 10.0.6 reports for each:

1. a ring (land 1.2 mm), a track 0.10 mm from it, on either face: a clearance error, 0.05 mm short;
2. a ring on the front only: the track on the front is short, the one on the back is not;
3. a square land, a pad of another net, a via: each 0.05 mm short;
4. the ring on the mask layers only, and a track 0.20 mm from a ring: nothing;
5. a bare hole (land as wide as its drill): still graded by its hole checks alone, as before.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


HEAD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user))
(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "ISO") (net 2 "S1")
'''
TAIL = '(gr_rect (start 0 0) (end 30 30) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))\n'


def fp(ref, x, y, pads):
    return (f'(footprint "t:{ref}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 -3) (layer "F.SilkS"))\n '
            + '\n '.join(pads) + ')\n')


def hole(size=1.2, layers='"*.Cu" "*.Mask"', shape='circle'):
    return f'(pad "" np_thru_hole {shape} (at 0 0) (size {size} {size}) (drill 0.6) (layers {layers}))'


def track(gap, r=0.6, layer='F.Cu'):
    """a 0.2 mm track of net 1 along the hole, GAP from a land of radius R round (15, 15)"""
    y = round(15 - r - gap - 0.1, 4)
    return f'(segment (start 10 {y}) (end 20 {y}) (width 0.2) (layer "{layer}") (net 1))\n'


def grade(td, name, pad, other):
    """check_drc's findings on the board, with no margin: (type, overlap) each"""
    p = os.path.join(td, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(HEAD + fp('H1', 15, 15, [pad]) + other + TAIL)
    classes = [dict(name='Default', clearance=0.15, track_width=0.2, via_diameter=0.6, via_drill=0.3, priority=2147483647)]
    with open(p[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_hole_clearance': 0.25}}},
                   'net_settings': {'classes': classes}, 'meta': {'version': 3}}, f)
    out = p[:-10] + '.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('check_drc.py'), p, '--clearance-margin', '0', '--quiet', '--json', out],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    if 'Traceback' in r.stderr or not os.path.exists(out):
        raise AssertionError(f'BROKEN TEST: check_drc.py ({r.returncode})\n{r.stdout[-800:]}{r.stderr[-1500:]}')
    with open(out, encoding='utf-8') as f:
        return sorted((v['type'], round(v.get('overlap_mm', 0.0), 4)) for v in json.load(f).get('items', []))


VIA = f'(via (at 15 {15 - 0.6 - 0.10 - 0.3}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2))\n'
PAD = fp('U9', 15, 15 - 0.6 - 0.10 - 0.25, ['(pad "1" smd rect (at 0 0) (size 1 0.5) (layers "F.Cu" "F.Mask") (net 2 "S1"))'])

with tempfile.TemporaryDirectory(prefix='npth_ring_') as td_:
    for what, pad_, other, want in (
            ('1. a ring, a track on the front 0.10 mm from it', hole(), track(0.10), [('pad-segment', 0.05)]),
            ('1. a ring, a track on the back 0.10 mm from it', hole(), track(0.10, layer='B.Cu'), [('pad-segment', 0.05)]),
            ('2. a ring on the front only, the track on the front', hole(layers='"F.Cu" "*.Mask"'), track(0.10), [('pad-segment', 0.05)]),
            ('2. a ring on the front only, the track on the back', hole(layers='"F.Cu" "*.Mask"'), track(0.10, layer='B.Cu'), []),
            ('3. a square land, a track 0.10 mm from it', hole(shape='rect'), track(0.10), [('pad-segment', 0.05)]),
            ('3. a ring, a pad of another net 0.10 mm from it', hole(), PAD, [('pad-pad', 0.05)]),
            ('3. a ring, a via 0.10 mm from it', hole(), VIA, [('pad-via', 0.05)]),
            ('4. a ring on the mask layers only', hole(layers='"*.Mask"'), track(0.10), []),
            ('4. a ring, a track 0.20 mm from it', hole(), track(0.20), []),
            ('5. a bare hole, a track 0.10 mm from its wall', hole(size=0.6), track(0.10, r=0.3), [('track-hole', 0.15)]),
            ('5. a bare hole, a track 0.30 mm from its wall', hole(size=0.6), track(0.30, r=0.3), [])):
        got = grade(td_, 'b%d' % N[0], pad_, other)
        check(f'{what}: {want or "nothing"}', got == want, str(got))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
