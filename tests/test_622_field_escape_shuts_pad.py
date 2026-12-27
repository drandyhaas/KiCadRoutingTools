#!/usr/bin/env python3
"""A pad the field shuts in with a ball's escape is left to the route step only where that ball has another place for
its via (awx/group_ends.py: field_walls, shut_by_escapes, _left_to_route, _via_places; awx/route_bus.py: walled_grade).

  python3 tests/test_622_field_escape_shuts_pad.py

A capacitor's supply pad on the back beneath a ball array, its net poured on an inner layer, a bus's vias on the sites
round it and one other net's -- the escape of the ball E beside it, whose via taken away would free the pad. Such a pad
was left to the route step, "its net's own copper laid again elsewhere". Beneath an array a ball has the few sites
round it: where the bus holds the others, E's via goes back where it stood, and one of the two nets shipped open. A
four-layer board: U1, 12 x 12 balls at 0.5 mm; C1 on the back beneath it; B0 the bus.

1. (the fixture) with E's via away the pad gets out; with it, shut in; free on the bare board.
2. SHUT: every other site of E's ball taken. The pad has a lesson: E's site left to no other net's via.
3. the control, MOVABLE: one site of E's ball free, from which the pad gets out. Left to the route, no lesson.
4. the control, ITS OWN PLACE: E's ball as in 2, the pad over an array's site no lane crosses. A via of its own net
   fits there with 0.024 mm to spare, less than the cage raster's cell: no lesson, the pad is no pad shut in.
5. the control, A SIGNAL'S PAD: the board of 2, the pad's net not poured. Its way is a route: left to the route.
6. the step's grade (walled_grade) names the pad of 2, not counted as walled in, and no control's.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
try:
    import scipy  # noqa: F401
except ImportError:
    print('SKIP: scipy is not installed (the cage test labels its raster with it)')
    sys.exit(77)

import route_bus as rb  # noqa: E402
import group_ends as ge  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]
PITCH, SITE = 0.5, 0.25
X0, Y0 = 20.0, 20.0             # (the site the pads are laid out from: between four balls, amid the array)
NETS = ['', 'B0', 'VX', 'E', 'G']   # (G: one more ball inside the array on a net, by which it is a ball array)


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def footprint(ref, x, y, pads, layer='F.Cu'):
    return (f'  (footprint "synth:{ref}" (layer "{layer}") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -4 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def pad(k, x, y, net, ref, layer='F.Cu', sx=0.4, sy=0.36, shape='rect'):
    of = f'(net {net} "{NETS[net]}") ' if net else ''
    return (f'    (pad "{k}" smd {shape} (at {x:.4f} {y:.4f}) (size {sx} {sy}) (layers "{layer}" "{layer[0]}.Mask") '
            f'{of}(uuid "{ref}-p{k}"))')


def via(x, y, net, uid):
    return (f'  (via (at {x:.4f} {y:.4f}) (size 0.25) (drill 0.15) (layers "F.Cu" "B.Cu") (net {net}) '
            f'(uuid "{uid}"))')


def seg(x1, y1, x2, y2, net, layer, uid, w=0.0762):
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {w}) (layer "{layer}") '
            f'(net {net}) (uuid "{uid}"))')


def board(kind, escape=True, field=True, poured=True):
    """KIND 'shut' / 'movable': the pad half a pitch off the sites' rows, so that two sites lie beneath it, a lane of
    the bus on In1 across both and one beside E's ball, which keeps its via to the sites; 'own': the pad over one site,
    a lane at E's ball alone"""
    # (the capacitor's pad VX, its other pad, and the ball whose via stands at the ring's place `at`)
    dy = 0.0 if kind == 'own' else SITE
    at = (PITCH, 0.0) if kind == 'own' else (PITCH, 2 * SITE)
    ball = (SITE, SITE) if kind == 'own' else (SITE, 3 * SITE)
    balls = []
    for i in range(12):
        for j in range(12):
            x, y = SITE + PITCH * (i - 6), SITE + PITCH * (j - 6)
            net = 3 if (round(x, 3), round(y, 3)) == ball else {(0, 0): 1, (9, 9): 4}.get((i, j), 0)
            balls.append(pad(f'{"ABCDEFGHJKLM"[j]}{i + 1}', x, y, net, 'U1', sx=0.23, sy=0.23, shape='circle'))
    items = [footprint('U1', X0, Y0, balls),
             footprint('C1', X0, Y0 + dy, [pad('1', 0, 0, 2, 'C1', 'B.Cu'), pad('2', 0, 0.68, 0, 'C1', 'B.Cu')],
                       'B.Cu'),
             footprint('R1', 40.0, 20.0, [pad(str(k), 1.5 * k, 0, net, 'R1') for k, net in enumerate((2, 3, 1))]),
             '' if not poured else
             '  (zone (net 2) (net_name "VX") (layer "In2.Cu") (uuid "z") (hatch edge 0.5) '
             '(connect_pads (clearance 0.09)) (min_thickness 0.1) (fill (thermal_gap 0.3) (thermal_bridge_width 0.3)) '
             '(polygon (pts (xy 1 1) (xy 59 1) (xy 59 39) (xy 1 39))))']
    if field:
        if kind == 'own':
            ring = [(i * PITCH, j * PITCH) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
            items.append(seg(X0 + SITE, Y0 - PITCH, X0 + SITE, Y0 + PITCH, 1, 'In1.Cu', 'lane', 0.07))
        else:
            ring = [(i * PITCH, j * PITCH) for i in (-1, 0, 1) for j in (-1, 0, 1, 2) if i or j not in (0, 1)]
            items += [seg(X0 + x, Y0 - PITCH, X0 + x, Y0 + 2 * PITCH, 1, 'In1.Cu', f'lane{x}') for x in (0.0, 0.24)]
        free = {'movable': (PITCH, 2 * PITCH)}.get(kind)
        for n, (x, y) in enumerate(ring):
            if (x, y) == at:
                if escape:
                    items += [via(X0 + x, Y0 + y, 3, 'esc'),
                              seg(X0 + ball[0], Y0 + ball[1], X0 + x, Y0 + y, 3, 'F.Cu', 'esc-leg')]
            elif (x, y) != free:
                items.append(via(X0 + x, Y0 + y, 1, f'b{n}'))
    head = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) '
            '(37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
            '  (setup (pad_to_mask_clearance 0))')
    edge = ('  (gr_rect (start 0 0) (end 60 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
            '(fill none) (uuid "edge"))')
    return '\n'.join([head] + [f'  (net {i} "{n}")' for i, n in enumerate(NETS)] + items + [edge, ')']) + '\n'


tmp = tempfile.mkdtemp()
try:
    def write(name, *a, **k):
        path = os.path.join(tmp, name + '.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(board(*a, **k))
        with contextlib.redirect_stdout(io.StringIO()):
            return path, parse_kicad_pcb(path)

    ids = {1, 2, 3}                                  # (every net's copper a wall)
    for case, what in (('shut', '2. SHUT'), ('movable', '3. MOVABLE'), ('own', '4. ITS OWN PLACE'),
                       ('signal', '5. A SIGNAL\'S PAD')):
        kind, of = ('shut', False) if case == 'signal' else (case, True)
        bare_p, bare = write(case + '_bare', kind, field=False, poured=of)
        fld_p, fld = write(case, kind, poured=of)
        _p, gone = write(case + '_gone', kind, escape=False, poured=of)
        rung = rb._cage_rung(fld)
        caged = lambda b: rb._caged_on(b, {'C1': ['1']}, ids, rung) == ['C1.1']           # noqa: E731
        check(f'1. (the fixture, {case}, rung {rung}) shut in with E\'s via, free without it and on the bare board',
              caged(fld) and not caged(gone) and not caged(bare), (caged(fld), caged(gone), caged(bare)))
        with contextlib.redirect_stdout(io.StringIO()):
            got = ge.field_walls(bare, bare_p, fld_p, ['U1'], ['B0'])
        mine = [(kd, [(round(x, 2), round(y, 2)) for x, y in w] if kd == 'sites' else w) for k, _n, kd, w in got
                if k == 'C1.1']
        if case == 'shut':
            check(f'{what}: E\'s site is the pad\'s lesson, left to no other net\'s via',
                  mine == [('sites', [(X0 + PITCH, Y0 + 2 * SITE)])], got)
        else:
            check(f'{what}: no lesson for the pad', mine == [], got)
        with contextlib.redirect_stdout(io.StringIO()):
            g = rb.walled_grade(bare_p, fld_p, ['U1'], ['B0'], log=lambda *a: None)
        want = ['C1.1'] if case == 'shut' else []
        check(f'6. the grade, {case}: {"named, not counted" if want else "not named"}',
              g['no_way'] == want and 'C1.1' not in g['walled'], (g['no_way'], g['walled']))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
