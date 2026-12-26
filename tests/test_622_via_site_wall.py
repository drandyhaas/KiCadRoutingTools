#!/usr/bin/env python3
"""A pad whose first join is one via is walled in when the step leaves it no via site of its own (awx/route_bus.py:
_layer_change, _via_on_copper, _site_free, _sites_closed, walled_grade, walls_made).

  python3 tests/test_622_via_site_wall.py

A four-sided package's supply pin on the front, its decoupler's pad on the back half a millimetre off: the two are
joined by one via between them. A bus's lanes laid across every site beside the pin on an inner layer leave the pin
no cage -- its front runs on round them to the rest of its net -- but no via, so the fanout drops it and a later
step's pairs close the front: the net ships open. On a synthetic four-layer board -- U1 a part with a bus pad and the
pin P (net VX, the front), C1's pad Q on VX on the back beside it, R1's pad on VX far off on the front -- with a
sheet of the bus's track on In1 over the pin's sites:

1. THE ONE-VIA JOIN (_layer_change), at the board's own cage rung (its via and clearance the reach):
   a. P, Q on the other layer within reach of its copper: a one-via join;
   b. Q on the other layer but past the reach: not asked (it may run on its own layer to a via on the way);
   c. Q on P's own layer: not asked;
   d. a via of VX already on Q's copper (a dog-bone): the change made, not asked;
   e. VX poured: its pour joins it, not asked;
   f. P and Q joined already, one piece of copper by a via 9 mm off: the join made, not asked.
2. THE SITE TEST (_sites_closed): the sheet over every site within reach closes P; the board without it leaves a
   site; a window in the sheet within reach of P leaves one; P and Q joined far off have nothing left to join.
3. THE GRADE (walled_grade): the sheet laid by the step -- P is no cage (the cage test frees it) but it is WALLED,
   and named apart (`no_site`), and Q with it (another part's pad beside the bus's copper, the same join read from
   its end); with the sheet on the board as it came too, the step made nothing.
4. THE REMEDY'S QUESTION (walls_made, pads asked): P and Q walled by the sheet's net, whose copper taken away frees
   a site.
5. THE REMEDY (route_lanes.lift_walls): the sheet a laid lane of B0's. P's and Q's ways out between the lanes ask no
   lane to move -- the cage test frees them -- but their wall is the join's via site, and walls_made's own test names
   B0's copper as it: B0 lifted and routed again (a stand-in route_lane, off the pin) round the join's site, and both
   reached. A remedy only for a wall the lanes make holds for a via site too: a way that asks no lane is no answer
   where the site does (a pad whose site the lift before it opened is left as laid, rightly).
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
try:
    import scipy  # noqa: F401
except ImportError:
    print('SKIP: scipy is not installed (the site test labels its raster with it)')
    sys.exit(77)

import route_bus as rb  # noqa: E402
import route_lanes as rl  # noqa: E402
import types  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402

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
EDGE = ('  (gr_rect (start 0 0) (end 50 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
        '(fill none) (uuid "edge"))')
CX, CY = 20.0, 16.0
NETS = ['', 'B0', 'VX']


def footprint(ref, x, y, pads, layer='F.Cu'):
    return (f'  (footprint "synth:{ref}" (layer "{layer}") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def pad(k, x, y, net, ref, layer='F.Cu', size=0.4):
    mask = 'B.Mask' if layer == 'B.Cu' else 'F.Mask'
    return (f'    (pad "{k}" smd rect (at {x} {y}) (size {size} {size}) (layers "{layer}" "{mask}") '
            f'(net {net} "{NETS[net]}") (uuid "{ref}-p{k}"))')


def seg(x1, y1, x2, y2, net, layer, w=0.1, uid='s'):
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {w}) (layer "{layer}") '
            f'(net {net}) (uuid "{uid}"))')


def board(q_dx=0.55, q_layer='B.Cu', sheet=False, window=False, dogbone=False, poured=False, joined=False):
    """U1: its bus pad (B0) 1.5 mm west of its pin P (VX) at (CX, CY); C1's pad Q on VX `q_dx` east of P on
    `q_layer`; R1's pad on VX 12 mm east on the front. `sheet`: B0's track rows on In1, a track apart (no via between
    them), over 1.2 mm round P -- `window` leaves a 0.7 mm hole in them 0.55 mm west of P; `dogbone`: a via of VX on a
    stub from Q; `poured`: a zone of VX; `joined`: P's track east on the front to a via of VX 9 mm off, past any view of
    the pin, and Q's on the back to that via"""
    items = [footprint('U1', CX, CY, [pad(1, -1.5, 0, 1, 'U1'), pad(2, 0, 0, 2, 'U1')]),
             footprint('C1', CX + q_dx, CY, [pad(1, 0, 0, 2, 'C1', layer=q_layer)]),
             footprint('R1', CX + 12, CY, [pad(1, 0, 0, 2, 'R1', size=0.8)])]
    # (B0's lane out of its pad on the front, so the bus's net has copper on the board)
    items.append(seg(CX - 1.5, CY, CX - 1.5, CY + 3, 1, 'F.Cu', uid='b0-lane'))
    if sheet:
        for k in range(25):
            dy = -1.2 + 0.1 * k
            spans = [(-1.2, 1.2)]
            if window and abs(dy) < 0.35:
                spans = [(-1.2, -0.9), (-0.2, 1.2)]
            for j, (a, b) in enumerate(spans):
                items.append(seg(CX + a, CY + dy, CX + b, CY + dy, 1, 'In1.Cu', uid=f'sheet-{k}-{j}'))
    if dogbone:
        items.append(seg(CX + q_dx, CY, CX + q_dx, CY + 0.6, 2, q_layer, uid='dog'))
        items.append(f'  (via (at {CX + q_dx:.4f} {CY + 0.6:.4f}) (size 0.3) (drill 0.15) (layers "F.Cu" "B.Cu") '
                     f'(net 2) (uuid "dog-via"))')
    if joined:
        items += [seg(CX, CY, CX + 9, CY, 2, 'F.Cu', uid='far-p'), seg(CX + q_dx, CY, CX + 9, CY, 2, q_layer, uid='far-q'),
                  f'  (via (at {CX + 9:.4f} {CY:.4f}) (size 0.3) (drill 0.15) (layers "F.Cu" "B.Cu") (net 2) (uuid "far-via"))']
    if poured:
        items.append('  (zone (net 2) (net_name "VX") (layer "In2.Cu") (uuid "z") (hatch edge 0.5) '
                     '(connect_pads (clearance 0.2)) (min_thickness 0.2) (fill (thermal_gap 0.3) '
                     '(thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 49 1) (xy 49 39) (xy 1 39))))')
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(NETS)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return p, parse_kicad_pcb(p)


def pin(pcb):
    return next(p for p in pcb.footprints['U1'].pads if p.pad_number == '2')


def fixed_of(pcb):
    return {i for i, nn in pcb.nets.items() if nn.name == 'B0'}


tmp = tempfile.mkdtemp()
try:
    _p, pcb = load(board(), tmp, 'a.kicad_pcb')
    rung = rb._cage_rung(pcb)
    reach = rb._site_reach(rung)
    print(f'(the cage rung {rung}, reach {reach:g} mm: its via and clearance)')
    check('(the fixture) the reach is read off the rung, not fixed', abs(reach - (rung[1] + rung[2])) < 1e-12, reach)

    # 1. the one-via join
    def asks(**kw):
        _p_, b = load(board(**kw), tmp, 'lc.kicad_pcb')
        poured = {z.net_id for z in (b.zones or ()) if z.net_id}
        return rb._layer_change(b, pin(b), poured, reach)
    check('1a. Q on the other layer within reach: a one-via join', asks() is True)
    check('1b. Q on the other layer past the reach: not asked', asks(q_dx=0.4 + reach + 0.5) is False)
    check('1c. Q on the pin\'s own layer: not asked', asks(q_layer='F.Cu') is False)
    check('1d. a via of the net on Q\'s copper already: the change made, not asked', asks(dogbone=True) is False)
    check('1e. the net poured: not asked', asks(poured=True) is False)
    check('1f. the two pads joined already by a via 9 mm off, past the view: not asked', asks(joined=True) is False)

    # 2. the site test
    def closed(**kw):
        _p_, b = load(board(**kw), tmp, 'sc.kicad_pcb')
        return rb._sites_closed(b, {'U1': ['1', '2']}, fixed_of(b), rung)
    check('2. the sheet over every site within reach: closed', closed(sheet=True) == ['U1.2'],
          closed(sheet=True))
    check('2. no sheet: a site', closed() == [], closed())
    check('2. the sheet, the two pads one piece of copper by a via far off: nothing left to join, not closed',
          closed(sheet=True, joined=True) == [], closed(sheet=True, joined=True))
    check('2. a window in the sheet within reach: a site', closed(sheet=True, window=True) == [],
          closed(sheet=True, window=True))

    # 3. the grade
    board_in, b_in = load(board(), tmp, 'input.kicad_pcb')
    routed, b_out = load(board(sheet=True), tmp, 'routed.kicad_pcb')
    check('3. (the cage test frees the pin: its front runs on round the sheet)',
          rb._caged_on(b_out, {'U1': ['2']}, fixed_of(b_out), rung) == [])
    with contextlib.redirect_stdout(io.StringIO()):
        g = rb.walled_grade(board_in, routed, ['U1'], ['B0'], log=lambda *a: None, field=board_in)
    check('3. the sheet laid by the step: the pin walled, and its decoupler\'s pad (the join from its end)',
          g['walled'] == ['U1.2', 'C1.1'], g['walled'])
    check('3. ...named apart, no via site of its own', g.get('no_site') == ['U1.2', 'C1.1'], g.get('no_site'))
    check('3. ...not by the field (the field the board as it came)', g['by_field'] == [], g['by_field'])
    with contextlib.redirect_stdout(io.StringIO()):
        g = rb.walled_grade(routed, routed, ['U1'], ['B0'], log=lambda *a: None)
    check('3. the sheet on the board as it came too: nothing made by the step', g['walled'] == [], g['walled'])
    with contextlib.redirect_stdout(io.StringIO()):
        g = rb.walled_grade(board_in, routed, ['U1'], ['B0'], log=lambda *a: None, pads=False)
    check('3. the balls\' cages alone (pads False): not asked', g['walled'] == [], g['walled'])

    # 4. the remedy's question
    with contextlib.redirect_stdout(io.StringIO()):
        w = rb.walls_made(board_in, routed, ['U1'], ['B0'], ['B0'], pads=True)
    check('4. walls_made: the pin and the pad walled by the sheet\'s net', w == {'U1.2': ['B0'], 'C1.1': ['B0']}, w)

    # 5. the remedy: the sheet B0's laid lane, lifted and routed again round P's via site
    laid_path, laid_b = load(board(sheet=True), tmp, 'laid.kicad_pcb')
    soft = {id(o): 'B0' for o in laid_b.segments if o.net_id == 1 and o.layer == 'In1.Cu'}
    with contextlib.redirect_stdout(io.StringIO()):
        ch = rb.ball_channel(laid_b, pin(laid_b), fixed_of(laid_b), rung, soft)
    with contextlib.redirect_stdout(io.StringIO()):
        cq = rb.ball_channel(laid_b, next(p for p in laid_b.footprints['C1'].pads), fixed_of(laid_b), rung, soft)
    check('5. (the fixture) P\'s and Q\'s ways out between the lanes ask no lane to move',
          ch is not None and rb.lanes_to_move(ch) == [] and cq is not None and rb.lanes_to_move(cq) == [],
          (ch and ch['lanes'], cq and cq['lanes']))
    check('5. (the fixture) ...their via site closed by the lane',
          rb._sites_closed(laid_b, {'U1': ['2'], 'C1': ['1']}, fixed_of(laid_b), rung) == ['U1.2', 'C1.1'],
          rb._sites_closed(laid_b, {'U1': ['2'], 'C1': ['1']}, fixed_of(laid_b), rung))
    calls = []

    class Lanes:
        """route_lane's stand-in: B0 laid again as one track on In1 3 mm south of the pin, clear of its sites"""
        members = ['B0']

        def virtual_of(self, later):
            return []

        def virtual_vias_of(self, later):
            return []

        def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
            calls.append((nm, list(virt_vias or [])))
            segs = [Segment(start_x=CX - 1.5, start_y=CY + 3.0, end_x=CX + 1.5, end_y=CY + 3.0, width=0.1,
                            layer='In1.Cu', net_id=1)]
            ctx.pcb.segments.extend(segs)
            return segs, []
    ctx = types.SimpleNamespace(pcb=laid_b, src_ref={'B0': 'U1'})
    sheet_ = [o for o in laid_b.segments if id(o) in soft]
    laid = {'B0': (Lanes(), list(sheet_), [])}
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rl.lift_walls(ctx, laid, {'B0'}, laid_path, ['B0'], 'U1', [o for o in laid_b.segments if id(o) not in soft],
                      list(laid_b.vias))
    said = out.getvalue()
    check('5. B0 lifted and routed again round the join\'s via site', bool(calls) and bool(calls[0][1])
          and 'WALLED IN by B0: lifted and routed again round its via site' in said, (calls, said[-600:]))
    check('5. ...P and Q reached: a site of their own again',
          rb._sites_closed(ctx.pcb, {'U1': ['2'], 'C1': ['1']}, fixed_of(ctx.pcb), rung) == [], said[-600:])
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
