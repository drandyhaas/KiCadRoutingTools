#!/usr/bin/env python3
"""The lanes keep their vias off a supply pin's way into the strip, a lay remedy too (awx/route_bus.py: kept_ways,
_ways_closed, walls_made; awx/joint_lanes.py: kept; awx/braid.py: setup; awx/route_lanes.py: lift_walls).

  python3 tests/test_622_supply_way_lanes.py

A row part's supply pin -- its net poured on another layer -- is joined by a via: the ends keep the place in the pin,
and the lanes were told nothing. A lane run over a connector's ground pin on the other face put its via just behind the
pin's inner end, the pin had no via site left, and its net shipped open; and a lane lifted off another walled pin and
routed again free did the same, its remedy kept because no question of the remedy's asked a supply pin for a via site.
On a synthetic four-layer board: J1 a connector of two rows of three pins on the back, its pin 2 on GND (poured on In2
only, its other pad far off), its pin 5 on the bus's net L0; a sheet of a fixed net W0 on the front leaves the lane L0
one corridor over row 1 to the strip between the rows:

1. WHAT THE PIN KEEPS (route_bus.kept_ways, on the field): the place in pin 2 and its way into the strip, a stroke a
   via wide from the pin's centre straight into the part to its inner end and a via's room past it; nothing for a pin
   of the bus's net; nothing where the field's copper of another net stands on the way.
2. TOLD TO THE LANES (joint_lanes.kept, read where braid.setup reads the bench): the group's record turned into the
   bus's flow frame (ROUND_EDITS_TURN, a quarter turn) and put on the turned bench as copper of GND, marked: the place
   at the pin's centre, the way into the part.
3. THE LANE (connect.connect, the lanes' own router) from the corridor's west end on the front to pin 5 on the back:
   told nothing, its via stands on pin 2's way and pin 2 has no way left (route_bus._ways_closed); told, its via stands
   clear of the place and the way, and pin 2 keeps a way.
4. THE REMEDY (route_lanes.lift_walls): ball 1 of U1 walled in by L0 as laid (a cage test's wall); L0 lifted and
   routed again free (a stand-in route_lane) with its via just behind pin 2's inner end -- refused, naming J1.2
   (walls_made asks a supply pin for a way: walls_elsewhere); the next site's route, clear of pin 2, kept.
5. ...AND NEVER FOUR VIAS ON A TRACK: laid again in no band a lane is asked on its own layers first, then on any; one that comes back with more vias on its way
   than a lane may have is not kept, and the next site is tried.
"""
import contextlib
import io
import json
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

import awx_settings  # noqa: E402
import connect as cn  # noqa: E402
import flow_frame as ff  # noqa: E402
import joint_lanes  # noqa: E402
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

    # 1. what the pin keeps
    kw = getattr(rb, 'kept_ways', None)
    kept = kw(b_field, ['J1'], {'L0', 'W0'}, VIA, CLR) if kw else []
    place = [k for k in kept if k.get('kind') == 'place']
    way = [k for k in kept if k.get('kind') == 'way']
    check('1. pin 2 keeps the place in it, at its centre, a via wide',
          len(place) == 1 and place[0]['pad'] == 'J1.2' and place[0]['at'] == [P2[0], P2[1]]
          and abs(place[0]['size'] - VIA) < 1e-9, kept)
    inner = P2[0] + 0.35 + VIA / 2 + CLR
    check('1. ...and its way into the strip: from its centre into the part to its inner end and a via\'s room past it',
          len(way) == 1 and way[0]['start'] == [P2[0], P2[1]] and way[0]['layer'] == 'B.Cu'
          and inner - 1e-6 <= way[0]['end'][0] <= inner + 0.05 + 1e-6 and abs(way[0]['end'][1] - P2[1]) < 1e-9
          and abs(way[0]['width'] - VIA) < 1e-9, kept)
    check('1. nothing for a pin of the bus\'s net (pin 5, L0)', all(k['pad'] != 'J1.5' for k in kept), kept)
    b_stub = load(write(board(stub=True), os.path.join(tmp, 'stub.kicad_pcb')))
    kept_s = kw(b_stub, ['J1'], {'L0', 'W0'}, VIA, CLR) if kw else []
    check('1. another net\'s track on the way: no way kept (the place in the pin still)',
          [k['kind'] for k in kept_s] == ['place'], kept_s)

    # 2. told to the lanes: the record turned into a quarter-turned frame and put on the turned bench
    gdir = os.path.join(tmp, 'group')
    os.makedirs(gdir)
    with open(os.path.join(gdir, 'group.json'), 'w') as f:
        json.dump({'buses': {}, 'rows': ['J1'], 'kept': kept}, f)
    q, cx, cy = 1, 25.0, 25.0
    bench = os.path.join(tmp, 'bench.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        bad = ff.turn_file(field, bench, q, cx, cy)
    check('2. (the fixture) the bench turned into the flow frame', not bad, bad)
    turn = lambda p: (cx + ff._q(p[0] - cx, p[1] - cy, q)[0], cy + ff._q(p[0] - cx, p[1] - cy, q)[1])  # noqa: E731
    told = load(bench)
    n0s, n0v = len(told.segments), len(told.vias)
    hook = getattr(joint_lanes, 'kept', None)
    with awx_settings.given({**awx_settings.environ(), 'GROUP_ENDS': gdir, 'ROUND_EDITS_TURN': f'{q},{cx},{cy}'}):
        n_told = hook(told) if hook else 0
    tp = turn(P2)
    kv = told.vias[n0v:]
    ks = told.segments[n0s:]
    check('2. the place in the pin: a via of GND at the turned pin\'s centre, marked',
          len(kv) == 1 and kv[0].net_id == gnd and math.hypot(kv[0].x - tp[0], kv[0].y - tp[1]) < 1e-6
          and str(kv[0].uuid).startswith('kept-'), [(v.x, v.y, v.net_id, v.uuid) for v in kv])
    tin = turn((inner, P2[1]))
    check('2. the way: a stroke of GND on the back from the turned centre into the part, marked',
          len(ks) == 1 and ks[0].net_id == gnd and ks[0].layer == 'B.Cu'
          and math.hypot(ks[0].start_x - tp[0], ks[0].start_y - tp[1]) < 1e-6
          and math.hypot(ks[0].end_x - tin[0], ks[0].end_y - tin[1]) < 0.06 and str(ks[0].uuid).startswith('kept-'),
          [(s.start_x, s.start_y, s.end_x, s.end_y, s.layer) for s in ks])
    p2t = pin2(told)
    check('2. the told copper is no copper of the pin\'s: it is still asked for a way (a supply pad)',
          getattr(rb, '_supply_pad', None) is not None and rb._supply_pad(told, p2t, rb._poured_layers(told)))
    with awx_settings.given({**awx_settings.environ(), 'GROUP_ENDS': '', 'ROUND_EDITS_TURN': f'{q},{cx},{cy}'}):
        none_ = load(bench)
        n_none = hook(none_) if hook else 0
    check('2. no group\'s ends: nothing told', n_none == 0 and len(none_.segments) == n0s, n_none)

    # 3. the lane: from the corridor's west end (T1's pad, the front) to pin 5's inner end (the back)
    a, b = turn((JX - 3.5, JY)), turn((JX + 1.5 - 0.35 + 0.05, JY))
    rung = rb._cage_rung(told)
    fixed = {l0, gnd, next(i for i, n in told.nets.items() if n.name == 'W0')}

    def lane(pcb):
        cfg = cn.make_config(pcb, TRK, CLR, VIA, 0.15, grid_step=0.025)
        with contextlib.redirect_stdout(io.StringIO()):
            return cn.connect(pcb, l0, a, 'F.Cu', b, 'B.Cu', cfg, margin=1.5)
    bare_ = load(bench)
    r0 = lane(bare_)
    way_t = (tp, tin)
    on_way = lambda v: dseg((v.x, v.y), *way_t) < VIA / 2 + CLR + v.size / 2 - 1e-3        # noqa: E731
    check('3. (the fixture) told nothing, the lane routes and its via stands on pin 2\'s way',
          r0 is not None and any(on_way(v) for v in r0[1]), r0 and [(v.x, v.y) for v in r0[1]])
    if r0 is not None:
        bare_.segments += r0[0]
        bare_.vias += r0[1]
        check('3. (the fixture) ...and pin 2 reaches no via site left (route_bus.ball_way)',
              rb.ball_way(bare_, pin2(bare_), fixed, rung) is None)
    r1 = lane(told)
    check('3. told, the lane routes', r1 is not None)
    if r1 is not None:
        vs = r1[1]
        check('3. ...its vias clear of the place in the pin and of the way into the strip',
              vs and all(not on_way(v) and math.hypot(v.x - tp[0], v.y - tp[1]) >= VIA + CLR - 1e-3 for v in vs),
              [(round(v.x, 3), round(v.y, 3)) for v in vs])
        check('3. ...its tracks on the pin\'s layer clear of the way',
              all(s.layer != 'B.Cu' or min(dseg((s.start_x, s.start_y), *way_t), dseg((s.end_x, s.end_y), *way_t),
                                               dseg(tp, (s.start_x, s.start_y), (s.end_x, s.end_y)),
                                               dseg(tin, (s.start_x, s.start_y), (s.end_x, s.end_y)))
                  >= VIA / 2 + CLR + s.width / 2 - 1e-3 for s in r1[0]))
        real = load(bench)
        real.segments += r1[0]
        real.vias += r1[1]
        closed = getattr(rb, '_ways_closed', None)
        check('3. ...and pin 2 keeps a way', rb.ball_way(real, pin2(real), fixed, rung) is not None
              and (closed is None or closed(real, {'J1': ['2']}, fixed, rung) == []))

    # 4. the remedy: L0 laid across ball 1's corridor, lifted, routed again free -- first with its via just behind
    # pin 2's inner end, then (the next site) far from it
    across = [seg(11, 8, 11, 12, 1, L, 0.2, f'up-{L}') for L in LAYERS]
    path = write(board(lane=across, west=True), os.path.join(tmp, 'laid.kicad_pcb'))
    pcb = load(path)
    site = (math.ceil((P2[0] + 0.35 + rung[1] / 2 + rung[2]) / 0.05 - 1e-6) * 0.05, P2[1])
    walls4 = {next(i for i, n in pcb.nets.items() if n.name == nm) for nm in ('L0', 'W0', 'GND')}
    check('4. (the fixture) as laid, ball 1 is walled in',
          bool(rb._caged_on(pcb, {'U1': ['1']}, walls4, rung, reach=rb._cage_reach(pcb, ['L0', 'W0']))))
    check('4. (the fixture) pin 2\'s one via site the strip behind it',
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
    check('4. the re-route with its via just behind pin 2 refused, naming the pin',
          sum(1 for _n, f_ in calls if f_) >= 2 and 'walled J1.2 in -- not kept' in said, (calls[:6], said[-600:]))
    check('4. the next site\'s re-route kept: ball 1 reached', 'U1.1 WALLED IN by L0' in said and 'reached' in said
          and not rb._caged_on(ctx.pcb, {'U1': ['1']}, walls4, rung, reach=rb._cage_reach(ctx.pcb, ['L0', 'W0'])),
          said[-600:])
    closed = getattr(rb, '_ways_closed', None)
    check('4. pin 2 keeps its way at the end', rb.ball_way(ctx.pcb, pin2(ctx.pcb), walls4, rung) is not None
          and (closed is None or closed(ctx.pcb, {'J1': ['2']}, walls4, rung) == []))

    # 5. never four vias on a track: the same wall, a lane laid again on its own layers refused by the router, on any with more vias than it may have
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
    check('5. a lane is asked on the layers it was laid on before it is asked on any', asked[:3] == [(False, None), (True, {s.layer for s in lane0}), (True, None)], asked[:4])
    check('5. four vias on its way are refused, none of that copper left on the board; the next site with three is kept',
          ends_ == 0 and len(laid['L0'][2]) == 3 == sum(v.net_id == l0 for v in ctx.pcb.vias), (ends_, len(laid['L0'][2]), sum(v.net_id == l0 for v in ctx.pcb.vias), asked))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
