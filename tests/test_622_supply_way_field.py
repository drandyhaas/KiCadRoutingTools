#!/usr/bin/env python3
"""A supply pad's way is a via site, not the view's edge: the field that leaves one none names it and keeps a place
for its own via (awx/route_bus.py: _supply_pad, _supply_way, _ways_closed, supply_pins; awx/group_ends.py: ways_on,
field_walls; awx/lattice_group.py: solve).

  python3 tests/test_622_supply_way_field.py

A supply pad -- a poured net's, its pour on another layer -- is joined to its net by a via. The cage test reads a way
to the view's edge as a way out, and a capacitor's rail pad whose every via site the field's inner lanes stood on, its
own layer open round them, passed every test of the field and shipped open. On a synthetic four-layer board -- C1's
pad 1 on the back (net VX, poured on In2 only), VX's other pad far off on R1, J1 a connector of two rows on the back
whose pin 2 is on VX too -- with a sheet of the bus's track (B0) on In1 over the whole view round C1.1 and J1:

1. (the fixture) on the field C1.1 is no cage -- its back runs on to the view's edge -- and reaches no via site
   (route_bus.ball_way, the step's own raster); on the bare board it does.
2. THE QUESTION (_ways_closed), at the board's own cage rung: C1.1 has no way on the field and one on the bare board; a
   via of VX the pad's layer reaches beside it is a way.
3. THE FIELD (group_ends.field_walls): C1.1 named, its lesson a place kept for its own via (kind None) -- and J1's pin,
   a row part's own (`rows`), named with no lesson ('pin'); the bare board as the field names nothing.
4. THE RELAY (lattice_group.solve, its laying stood in for): round 1's field names C1.1 and the field is laid again
   with C1.1's place kept (`far`); round 2's field, a via of VX on that place, names nothing and the relay ends.
"""
import contextlib
import io
import json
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
    print('SKIP: scipy is not installed (the site test labels its raster with it)')
    sys.exit(77)

import route_bus as rb  # noqa: E402
import group_ends as ge  # noqa: E402
import lattice_group as lg  # noqa: E402
import lattice_ends as le  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


HEAD = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
        '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
        '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) '
        '(37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
        '  (setup (pad_to_mask_clearance 0))')
EDGE = ('  (gr_rect (start 0 0) (end 60 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
        '(fill none) (uuid "edge"))')
NETS = ['', 'B0', 'VX', 'S1']
CX, CY = 20.0, 20.0             # (C1.1)


def footprint(ref, x, y, pads, layer='F.Cu'):
    return (f'  (footprint "synth:{ref}" (layer "{layer}") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def pad(k, x, y, net, ref, layer='F.Cu', sx=0.5, sy=0.5):
    mask = 'B.Mask' if layer == 'B.Cu' else 'F.Mask'
    return (f'    (pad "{k}" smd rect (at {x} {y}) (size {sx} {sy}) (layers "{layer}" "{mask}") '
            f'(net {net} "{NETS[net]}") (uuid "{ref}-p{k}"))')


def seg(x1, y1, x2, y2, net, layer, w=0.1, uid='s'):
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {w}) (layer "{layer}") '
            f'(net {net}) (uuid "{uid}"))')


def via(x, y, net, uid):
    return (f'  (via (at {x:.4f} {y:.4f}) (size 0.3) (drill 0.15) (layers "F.Cu" "B.Cu") (net {net}) '
            f'(uuid "{uid}"))')


def board(sheet=False, own_via=None):
    """C1 on the back, its pad 1 VX at (CX, CY); R1's pad VX far off; J1 a connector of two rows of three pins on the
    back, 4 mm east of C1, its pin 2 VX; U1 B0's pad far off with B0's lane out of it. `sheet`: B0's track rows on In1,
    a track apart, over 5 mm round C1.1 and J1 -- no via fits in it; `own_via` (x, y): a via of VX there, a hole in
    the sheet round it"""
    jx, jy = CX + 4.0, CY
    jpins = [pad(str(1 + i), -1.5, -0.4 + 0.4 * i, 2 if i == 1 else 0, 'J1', 'B.Cu', 0.7, 0.2) for i in range(3)] + \
        [pad(str(4 + i), 1.5, -0.4 + 0.4 * i, 0, 'J1', 'B.Cu', 0.7, 0.2) for i in range(3)]
    items = [footprint('C1', CX, CY, [pad('1', 0, 0, 2, 'C1', 'B.Cu'), pad('2', 1.0, 0, 0, 'C1', 'B.Cu')], 'B.Cu'),
             footprint('J1', jx, jy, jpins, 'B.Cu'),
             footprint('R1', 50.0, CY, [pad('1', 0, 0, 2, 'R1', sx=0.8, sy=0.8)]),
             footprint('U1', 8.0, 35.0, [pad('1', 0, 0, 1, 'U1'), pad('2', 2.0, 0, 3, 'U1')]),
             footprint('R2', 50.0, 35.0, [pad('1', 0, 0, 3, 'R2')]),
             seg(8.0, 35.0, 8.0, 38.0, 1, 'F.Cu', uid='b0-lane'),
             '  (zone (net 2) (net_name "VX") (layer "In2.Cu") (uuid "z") (hatch edge 0.5) '
             '(connect_pads (clearance 0.2)) (min_thickness 0.2) (fill (thermal_gap 0.3) '
             '(thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 59 1) (xy 59 39) (xy 1 39))))']
    if sheet:
        k = 0
        y = CY - 5.0
        while y <= CY + 5.0 + 1e-9:
            if own_via and abs(y - own_via[1]) < 0.36:
                items.append(seg(CX - 5.0, y, own_via[0] - 0.36, y, 1, 'In1.Cu', uid=f'sh{k}a'))
                items.append(seg(own_via[0] + 0.36, y, CX + 9.0, y, 1, 'In1.Cu', uid=f'sh{k}b'))
            else:
                items.append(seg(CX - 5.0, y, CX + 9.0, y, 1, 'In1.Cu', uid=f'sh{k}'))
            k += 1
            y += 0.1
    if own_via:
        items.append(via(own_via[0], own_via[1], 2, 'own'))
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(NETS)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def write(text, path):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


def load(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def c1(pcb):
    return next(p for p in pcb.footprints['C1'].pads if p.pad_number == '1')


tmp = tempfile.mkdtemp()
try:
    bare = write(board(), os.path.join(tmp, 'bare.kicad_pcb'))
    field = write(board(sheet=True), os.path.join(tmp, 'field.kicad_pcb'))
    b_bare, b_field = load(bare), load(field)
    rung = rb._cage_rung(b_field)
    walls_ = {1, 2}                                     # (the bus's net and the poured one: the cage test's walls)
    print(f'(the cage rung {rung})')

    # 1. the fixture
    check('1. (the fixture) on the field C1.1 is no cage: its back runs on to the view\'s edge',
          rb._caged_on(b_field, {'C1': ['1']}, walls_, rung) == [])
    check('1. (the fixture) ...and reaches no via site in the view', rb.ball_way(b_field, c1(b_field), walls_, rung)
          is None)
    check('1. (the fixture) on the bare board it reaches one', rb.ball_way(b_bare, c1(b_bare), walls_, rung)
          is not None)

    # 2. the question
    closed = getattr(rb, '_ways_closed', None)
    if closed is None:
        check('2. the question asked (route_bus._ways_closed)', False, 'no such question')
    else:
        check('2. C1.1 has no way on the field', closed(b_field, {'C1': ['1']}, walls_, rung) == ['C1.1'],
              closed(b_field, {'C1': ['1']}, walls_, rung))
        check('2. ...and one on the bare board', closed(b_bare, {'C1': ['1']}, walls_, rung) == [])
        with_via = load(write(board(sheet=True, own_via=(CX - 1.2, CY)), os.path.join(tmp, 'via.kicad_pcb')))
        check('2. a via of its net its layer reaches beside it is a way',
              closed(with_via, {'C1': ['1']}, walls_, rung) == [], closed(with_via, {'C1': ['1']}, walls_, rung))
        check('2. a pad not of a poured net is not asked (C1.2, no net)',
              closed(b_field, {'C1': ['2']}, walls_, rung) == [])

    # 3. the field
    with contextlib.redirect_stdout(io.StringIO()):
        got = ge.field_walls(b_bare, bare, field, ['U1'], ['B0'])
    kinds = {k: kind for k, _n, kind, _w in got}
    check('3. the field names C1.1, its lesson a place kept for its own via (kind None)',
          'C1.1' in kinds and kinds['C1.1'] is None, got)
    check('3. ...said: no via site its layer reaches', any(k == 'C1.1' and 'no via site' in str(w)
                                                          for k, _n, _k, w in got), got)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got_r = ge.field_walls(b_bare, bare, field, ['U1'], ['B0'], rows=['J1'])
        kinds_r = {k: kind for k, _n, kind, _w in got_r}
        check('3. J1\'s pin 2, a row part\'s own (rows), named with no lesson (\'pin\')', kinds_r.get('J1.2') == 'pin',
              got_r)
        check('3. ...and without rows, asked as another part\'s pad (a place kept, kind None)',
              'J1.2' in kinds and kinds['J1.2'] is None, got)
    except TypeError as e:
        check('3. field_walls takes the row parts (rows)', False, e)
    with contextlib.redirect_stdout(io.StringIO()):
        got0 = ge.field_walls(b_bare, bare, bare, ['U1'], ['B0'])
    check('3. the bare board as the field: nothing named', got0 == [], got0)

    # 4. the relay: solve() with its laying stood in for -- round 1 lays the sheet, round 2 the sheet with a via of
    # VX on C1.1's place (the lesson's), each as the field in OUT
    out = os.path.join(tmp, 'group')
    os.makedirs(out)
    fars, said = [], io.StringIO()

    def stand_in(cap_dir, board_, out_, passes, ban, starts=None, measure_only=False, laid=None, keep=None, far=(),
                 prev=None, claim=None):
        fars.append(set(far))
        src = board(sheet=True, own_via=(CX - 0.7, CY)) if 'C1.1' in far else board(sheet=True)
        write(src, os.path.join(out_, 'shared_field.kicad_pcb'))
        with open(os.path.join(out_, 'group.json'), 'w') as f:
            json.dump({'buses': {}, 'rows': ['J1'], 'kept': []}, f)
        return 0, load(bare), ['U1'], ['B0'], 0, [0, 1.0, 0], None, (None, None, None, [])
    lg_solve, lg_starts, le_carried = lg._solve, lg.STARTS, le.CARRIED
    lg._solve, lg.STARTS, le.CARRIED = stand_in, 1, [True]
    try:
        with contextlib.redirect_stdout(said):
            rc = lg.solve(tmp, bare, out)
    finally:
        lg._solve, lg.STARTS, le.CARRIED = lg_solve, lg_starts, le_carried
    text = said.getvalue()
    check('4. round 1\'s field names C1.1 -- a place kept for its own via',
          'C1.1 (VX): no via site its layer reaches' in text and 'a place kept for its own via' in text, text[-800:])
    check('4. ...and the field laid again with C1.1\'s place kept (far)', len(fars) >= 2 and 'C1.1' in fars[1],
          fars)
    check('4. J1\'s pin named with no lesson, no place kept for it', 'J1.2 (VX): NO WAY KEPT' in text
          and all('J1.2' not in f_ for f_ in fars), (fars, text[-800:]))
    check('4. round 2\'s field, a via of VX on that place, names nothing: the relay ends there', len(fars) == 2
          and rc == 0 and 'the field walls in 0 pad(s)' in text, (fars, rc, text[-600:]))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
