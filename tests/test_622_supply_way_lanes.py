#!/usr/bin/env python3
"""A lay remedy keeps a supply pin's way (awx/route_bus.py: _ways_closed, walls_made; awx/route_lanes.py: lift_walls).

  python3 tests/test_622_supply_way_lanes.py

A row part's supply pin -- its net poured on another layer -- is joined by a via. A lane lifted off another walled pin and routed again free put its via just
behind the pin's inner end; the pin had no via site left and its net shipped open, the remedy kept because no question of the remedy's asked a supply pin
for a via site. On a synthetic four-layer board: J1 a connector of two rows of three pins on the back, its pin 2 on GND (poured on In2 only, its other pad
far off), its pin 5 on the bus's net L0; a sheet of a fixed net W0 on the front leaves the lane L0 one corridor over row 1 to the strip between the rows:

1. THE REMEDY (route_lanes.lift_walls): ball 1 of U1 walled in by L0 as laid (a cage test's wall); L0 lifted and
   routed again free (a stand-in route_lane) with its via just behind pin 2's inner end -- refused, naming J1.2
   (walls_made asks a supply pin for a way: walls_elsewhere); the next site's route, clear of pin 2, kept.
2. ...AND NEVER FOUR VIAS ON A TRACK: laid again in no band a lane is asked on its own layers first, then on any; one that comes back with more vias on its way
   than a lane may have is not kept, and the next site is tried.
3. ...AND NOT ACROSS WHAT THE OTHER BUSES HAVE PLANNED: laid again in no band it is given their planned lanes and vias to keep off (joint_lanes.foreign, every
   bus's, whatever the standing order); in its band, which was made with them, it is not.
   Where no via site serves so, those no lane found a way round are asked again without them, last of all.
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile
import types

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
import route_lanes as rl  # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402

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
EDGE = ('  (gr_rect (start 0 0) (end 50 50) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
        '(fill none) (uuid "edge"))')
NETS = ['', 'L0', 'W0', 'GND', 'NA', 'NB']
VIA, CLR, TRK = 0.3, 0.09, 0.09            # (the run's sizes: the lanes', and the places the ends keep)
JX, JY = 21.5, 30.0                        # (J1's centre: row 1 at x 20, row 2 at x 23; pin 2 at (20, 30))
P2 = (JX - 1.5, JY)
CORR = 21.0                                # (the front free west of x 21 in the corridor, y 28.6 to 31.4)
LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')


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


def corridors():
    """W0's walls on every layer round U1's two balls (route_lanes' remedy test's): ball 1's corridor y 8-12, ball 2's
    y 12-16, 5 to 30 mm along, ball 1's closed behind it at x 9"""
    out = []
    for L in LAYERS:
        for y in (8, 12, 16):
            out.append(seg(5, y, 30, y, 2, L, 0.2, f'w-{L}-{y}'))
        out += [seg(9, 8, 9, 12, 2, L, 0.2, f'w-{L}-x9'), seg(5, 12, 5, 16, 2, L, 0.2, f'w-{L}-x5'),
                seg(30, 8, 30, 16, 2, L, 0.2, f'w-{L}-x30')]
    return out


def sheet():
    """W0's sheet on the front round J1, a track apart: open west of x 21 between y 28.6 and 31.4 (the corridor over
    row 1 and the pin's place), closed everywhere else round it -- and on the back west of row 1, so a lane from the
    corridor's west end reaches the strip over row 1 on the front"""
    out = []
    for k in range(81):
        y = JY - 4.0 + 0.1 * k
        if abs(y - JY) < 1.45:
            out.append(seg(CORR + 0.05, y, JX + 4.0, y, 2, 'F.Cu', uid=f'sh{k}'))
        else:
            out.append(seg(JX - 7.0, y, JX + 4.0, y, 2, 'F.Cu', uid=f'sh{k}'))
        out.append(seg(JX - 7.0, y, P2[0] - 0.5, y, 2, 'B.Cu', uid=f'sb{k}'))
    return out


def sheet_strip():
    """W0's sheet on the front over all of J1's row 1 and west of it, a track apart, but for a hole in the strip behind
    pin 2: one column of via sites there, a via's room past its inner end -- the pin's one via site"""
    out = []
    for k in range(81):
        y = JY - 4.0 + 0.1 * k
        if abs(y - JY) < 0.6:
            out.append(seg(JX - 7.0, y, P2[0] + 0.3, y, 2, 'F.Cu', uid=f'sx{k}a'))
            out.append(seg(P2[0] + 0.9, y, JX + 4.0, y, 2, 'F.Cu', uid=f'sx{k}b'))
        else:
            out.append(seg(JX - 7.0, y, JX + 4.0, y, 2, 'F.Cu', uid=f'sx{k}'))
    return out


def board(lane=(), more=(), stub=False, west=False):
    """J1 (two rows of three pins on the back, 0.7 x 0.2 at a 0.4 pitch; pin 2 GND, pin 5 L0), GND's other pad and a
    pour of it on In2, U1's balls in W0's corridors with their nets' far pads, L0's own pad at the corridor's west end;
    `lane` L0's copper, `more` any other; `stub`: a track of NB on the back just behind pin 2 (the field's copper on
    its way); `west`: W0's sheet over the corridor too (pin 2's only via site the strip behind it)"""
    pins = [pad(str(1 + i), -1.5, -0.4 + 0.4 * i, 3 if i == 1 else 0, 'J1', 'B.Cu', 0.7, 0.2) for i in range(3)] + \
        [pad(str(4 + i), 1.5, -0.4 + 0.4 * i, 1 if i == 1 else 0, 'J1', 'B.Cu', 0.7, 0.2) for i in range(3)]
    items = [footprint('J1', JX, JY, pins, 'B.Cu'),
             footprint('C9', 40.0, 40.0, [pad('1', 0, 0, 3, 'C9')]),
             footprint('T1', JX - 3.5, JY, [pad('1', 0, 0, 1, 'T1', sx=0.3, sy=0.3)]),
             footprint('U1', 10, 12, [pad('1', 0, -2, 4, 'U1'), pad('2', 0, 2, 5, 'U1')]),
             footprint('R1', 25, 10, [pad('1', 0, 0, 4, 'R1')]),
             footprint('R2', 25, 14, [pad('1', 0, 0, 5, 'R2')]),
             '  (zone (net 3) (net_name "GND") (layer "In2.Cu") (uuid "z") (hatch edge 0.5) '
             '(connect_pads (clearance 0.2)) (min_thickness 0.2) (fill (thermal_gap 0.3) '
             '(thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 49 1) (xy 49 49) (xy 1 49))))'] + corridors()
    items += sheet_strip() if west else sheet()
    if stub:
        items.append(seg(P2[0] + 0.6, JY - 0.6, P2[0] + 0.6, JY + 0.6, 5, 'B.Cu', 0.09, 'nb-stub'))
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(NETS)] + items + list(lane) + list(more) + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def write(text, path):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


def load(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def pin2(pcb):
    return next(p for p in pcb.footprints['J1'].pads if p.pad_number == '2')


def dseg(q, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / L))
    return math.hypot(q[0] - a[0] - t * dx, q[1] - a[1] - t * dy)


tmp = tempfile.mkdtemp()
try:
    field = write(board(), os.path.join(tmp, 'field.kicad_pcb'))
    b_field = load(field)
    gnd = next(i for i, n in b_field.nets.items() if n.name == 'GND')
    l0 = next(i for i, n in b_field.nets.items() if n.name == 'L0')

    rung = rb._cage_rung(b_field)
    # 1. the remedy: L0 laid across ball 1's corridor, lifted, routed again free -- first with its via just behind
    # pin 2's inner end, then (the next site) far from it
    across = [seg(11, 8, 11, 12, 1, L, 0.2, f'up-{L}') for L in LAYERS]
    path = write(board(lane=across, west=True), os.path.join(tmp, 'laid.kicad_pcb'))
    pcb = load(path)
    site = (math.ceil((P2[0] + 0.35 + rung[1] / 2 + rung[2]) / 0.05 - 1e-6) * 0.05, P2[1])
    walls4 = {next(i for i, n in pcb.nets.items() if n.name == nm) for nm in ('L0', 'W0', 'GND')}
    check('1. (the fixture) as laid, ball 1 is walled in',
          bool(rb._caged_on(pcb, {'U1': ['1']}, walls4, rung, reach=rb._cage_reach(pcb, ['L0', 'W0']))))
    check('1. (the fixture) pin 2\'s one via site the strip behind it',
          rb.ball_way(pcb, pin2(pcb), walls4, rung) is not None)
    calls = []

    class Lanes:
        """route_lane's stand-in: in its band no route; free, L0 laid again off ball 1's corridor with a via -- first
        just behind pin 2's inner end, then 3 mm south of J1"""
        members = ['L0']

        def virtual_of(self, later):
            return []

        def virtual_vias_of(self, later):
            return []

        def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
            calls.append((nm, free))
            if not free:
                return None
            n_free = sum(1 for _n, f_ in calls if f_)
            at = site if n_free == 1 else (JX, JY + 6.0)
            segs = [Segment(start_x=at[0], start_y=at[1], end_x=at[0], end_y=at[1] + 3.0, width=0.09, layer='In1.Cu',
                            net_id=l0)]
            vs = [Via(x=at[0], y=at[1], size=VIA, drill=0.15, layers=['F.Cu', 'B.Cu'], net_id=l0)]
            ctx.pcb.segments.extend(segs)
            ctx.pcb.vias.extend(vs)
            return segs, vs
    ctx = types.SimpleNamespace(pcb=pcb, src_ref={'L0': 'U1'})
    lane0 = [s for s in pcb.segments if s.net_id == l0 and s.start_x == 11]
    laid = {'L0': (Lanes(), list(lane0), [])}
    base_s = [s for s in pcb.segments if s not in lane0]
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rl.lift_walls(ctx, laid, {'L0'}, path, ['L0', 'W0'], 'U1+J1', base_s, list(pcb.vias))
    said = out.getvalue()
    check('1. the re-route with its via just behind pin 2 refused, naming the pin',
          sum(1 for _n, f_ in calls if f_) >= 2 and 'walled J1.2 in -- not kept' in said, (calls[:6], said[-600:]))
    check('1. the next site\'s re-route kept: ball 1 reached', 'U1.1 WALLED IN by L0' in said and 'reached' in said
          and not rb._caged_on(ctx.pcb, {'U1': ['1']}, walls4, rung, reach=rb._cage_reach(ctx.pcb, ['L0', 'W0'])),
          said[-600:])
    closed = getattr(rb, '_ways_closed', None)
    check('1. pin 2 keeps its way at the end', rb.ball_way(ctx.pcb, pin2(ctx.pcb), walls4, rung) is not None
          and (closed is None or closed(ctx.pcb, {'J1': ['2']}, walls4, rung) == []))

    # 2. never four vias on a track: the same wall, a lane laid again on its own layers refused by the router, on any with more vias than it may have
    pcb = load(path)
    asked = []

    class Weaver(Lanes):
        def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
            asked.append((free, layers))
            if not free or layers is not None:
                return None
            many = sum(1 for f_, L_ in asked if f_ and L_ is None) == 1
            vs = [Via(x=JX + 1.5 * k, y=JY + 6.0, size=VIA, drill=0.15, layers=['F.Cu', 'B.Cu'], net_id=l0) for k in range(4 if many else 3)]
            segs = [Segment(start_x=JX, start_y=JY + 6.0, end_x=JX, end_y=JY + 9.0, width=0.09, layer='In1.Cu', net_id=l0)]
            ctx.pcb.segments.extend(segs)
            ctx.pcb.vias.extend(vs)
            return segs, vs
    ctx = types.SimpleNamespace(pcb=pcb, src_ref={'L0': 'U1'})
    lane0 = [s for s in pcb.segments if s.net_id == l0 and s.start_x == 11]
    laid, ends_ = {'L0': (Weaver(), list(lane0), [])}, sum(v.net_id == l0 for v in pcb.vias)
    with contextlib.redirect_stdout(out):
        rl.lift_walls(ctx, laid, {'L0'}, path, ['L0', 'W0'], 'U1+J1', [s for s in pcb.segments if s not in lane0], list(pcb.vias))
    check('2. a lane is asked on the layers it was laid on before it is asked on any', asked[:3] == [(False, None), (True, {s.layer for s in lane0}), (True, None)], asked[:4])
    check('2. four vias on its way are refused, none of that copper left on the board; the next site with three is kept',
          ends_ == 0 and len(laid['L0'][2]) == 3 == sum(v.net_id == l0 for v in ctx.pcb.vias), (ends_, len(laid['L0'][2]), sum(v.net_id == l0 for v in ctx.pcb.vias), asked))

    # 3. the other buses' plans: a lane and a via of one that is not laid yet -- in the frame the lanes are laid in, the board turned over in memory or not
    import joint_lanes
    real = joint_lanes.foreign
    for M in (None, lambda x, y: (x, 50.0 - y)):
        pcb, given, told = load(path), [], []

        def foreign(on, every=False):
            given.append(every)
            on.segments.append(Segment(start_x=30.0, start_y=5.0, end_x=30.0, end_y=45.0, width=0.09, layer='F.Cu', net_id=gnd, uuid='joint-K-0'))
            on.vias.append(Via(x=30.0, y=44.0, size=VIA, drill=0.15, layers=['F.Cu', 'B.Cu'], net_id=gnd, uuid='joint-K-v1'))
            return 2
        line, via = (((30.0, 5.0), (30.0, 45.0), 'F.Cu'), (30.0, 44.0)) if M is None else (((30.0, 45.0), (30.0, 5.0), 'B.Cu'), (30.0, 6.0))

        class Reader(Lanes):
            def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
                told.append((free, line in virt, via in virt_vias))          # noqa: B023
        n0 = len(pcb.segments), len(pcb.vias)
        ctx = types.SimpleNamespace(pcb=pcb, src_ref={'L0': 'U1'}, M=M)
        lane0 = [s for s in pcb.segments if s.net_id == l0 and s.start_x == 11]
        joint_lanes.foreign = foreign
        try:
            with contextlib.redirect_stdout(out):
                rl.lift_walls(ctx, {'L0': (Reader(), list(lane0), [])}, {'L0'}, path, ['L0', 'W0'], 'U1+J1', [s for s in pcb.segments if s not in lane0], list(pcb.vias))
        finally:
            joint_lanes.foreign = real
        free_ = [t for t in told if t[0]]
        kept = sum(t[1] for t in free_)
        check(f'3. in no band it is given every other bus\'s planned lanes and vias to keep off, in its band not{"" if M is None else " (the board turned over)"}',
              free_ and all(all(t) for t in free_[:kept]) and not any(a_ or b_ for f_, a_, b_ in told if not f_) and given == [True], (told[:4], given))
        check('3. ...without them only when every site has been asked with them', kept > 2 and len(free_) == 2 * kept and not any(a_ or b_ for _f, a_, b_ in free_[kept:]), (kept, free_))
        check('3. ...none of which stays on the board', (len(ctx.pcb.segments), len(ctx.pcb.vias)) == n0, (len(ctx.pcb.segments), len(ctx.pcb.vias), n0))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
