#!/usr/bin/env python3
"""The bus step leaves other parts room for their own ways out (awx/whole_ctx.pin_fronts and front_hits, the solve's
price on them; awx/field_ties.rails_before and lay_rails, the packs' rail pads tied before the lanes).

  python3 tests/test_622_lane_room_for_parts.py

A lane laid on an outer layer along another part's row of pins takes the run each pin leaves by, and a pull part's
supply pad that reaches its rail through a via alone has no via place left once the lanes stand round it. The solve
prices a lane in front of such a pin, and the pull's rail pad is given its via before the lanes are planned.

1. pin_fronts: a row's pin on an outer layer, of a net with another pad and no copper on it yet, has a front: from its
   outer end straight out, away from its part's centre, `depth` long; not a pin of a bus net, of a net with one pad,
   one copper already reaches, a square pad (a ball), a drilled pin, a pin on an inner layer, a part of too few pads
   or a skipped part;
2. front_hits: a reference route along the row within reach of the fronts names the part and layer and the stretch of
   route beside them, one front a pin; a route out of reach, or one of the part's own nets, names none;
3. rails_before: a pack's pad (a part with a pad on a lane's net, no bus end) on a net poured on an inner layer alone,
   no copper joining it; not its lane pad, a pad of a net poured on its own layer, a part with no lane pad, or a bus
   end's pad;
4. lay_rails: the pad is given a track on its layer to a via of its net beside it, inside the pour, away from its
   part's other pad, clear of other nets' copper; once tied it is no pad of rails_before; walled round by another
   net's vias, or with its pour nowhere beside it, it is named left and nothing is laid.
"""
import os
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
os.environ.pop('AWX_RULES', None)
import field_ties as ft  # noqa: E402
import whole_ctx as wc  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


CU4 = BoardInfo(layers={}, copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 40.0, 40.0))

# ---- 1. pin_fronts
# a part of twelve pins round (10, 10): three a side, 0.25 x 0.6, the long side pointing out of the part
pins, nets = [], {}


def pin(k, x, y, sx, sy, net, **kw):
    p = make_pad(net, x, y, ref='Q', num=str(k), net_name=f'P{net}', size_x=sx, size_y=sy, **kw)
    pins.append(p)
    return p


side = [-0.5, 0.0, 0.5]
k = 0
for i, d in enumerate(side):                       # west and east: wide in x
    pin(k := k + 1, 8.0, 10 + d, 0.6, 0.25, 10 + i)
    pin(k := k + 1, 12.0, 10 + d, 0.6, 0.25, 20 + i)
for i, d in enumerate(side):                       # north and south: tall in y
    pin(k := k + 1, 10 + d, 8.0, 0.25, 0.6, 30 + i)
    pin(k := k + 1, 10 + d, 12.0, 0.25, 0.6, 40 + i)
far = [make_pad(n, 30.0, 30.0 + 0.3 * j, ref='Z', num=str(j), net_name=f'P{n}') for j, n in
       enumerate([10, 11, 12, 20, 21, 22, 30, 31, 32, 40, 41, 42])]          # each net's other pad
for p in pins + far:
    nets.setdefault(p.net_id, make_net(p.net_id, f'P{p.net_id}', pads=[]))
    nets[p.net_id].pads.append(p)
nets[22].pads = [pins[5]]                          # a net of one pad (east, y 10.5)
fps = {'Q': types.SimpleNamespace(reference='Q', pads=pins), 'Z': types.SimpleNamespace(reference='Z', pads=far)}
segs = [make_seg(12.0, 9.5, 13.0, 9.5, net_id=21, layer='F.Cu', width=0.1)]          # copper already on east y 10.0?
segs = [make_seg(12.0, 10.0, 13.0, 10.0, net_id=21, layer='F.Cu', width=0.1)]        # ...reaches the east pin at y 10
pcb = make_pcb(nets=nets, footprints=fps, segments=segs, vias=[], board_info=CU4)
F = wc.pin_fronts(pcb, kids={30}, skip=set(), outer=('F.Cu', 'B.Cu'), depth=1.0, parts=8, aspect=1.5)
got = {(f[0], round(f[2][0], 3), round(f[2][1], 3), round(f[3][0], 3), round(f[3][1], 3)) for f in F}
check(('Q', 7.7, 9.5, 6.7, 9.5) in got and ('Q', 12.3, 9.5, 13.3, 9.5) in got and ('Q', 10.5, 7.7, 10.5, 6.7) in got
      and ('Q', 10.0, 12.3, 10.0, 13.3) in got,
      '1. a pin\'s front runs from its outer end straight out, away from the part\'s centre, depth long, on all sides')
check(all(f[1] == 'F.Cu' and abs(f[4] - 0.125) < 1e-9 for f in F), '1. ...on its own layer, its half width the pin\'s')
check(('Q', 9.5, 7.7, 9.5, 6.7) not in got, '1. not a pin of a bus net (kids)')
check(('Q', 12.3, 10.5, 13.3, 10.5) not in got, '1. not a pin of a net with no other pad')
check(('Q', 12.3, 10.0, 13.3, 10.0) not in got, '1. not a pin its net\'s copper already reaches')
check(len(F) == 9, f'1. nine fronts of twelve pins -- {len(F)}')
check(wc.pin_fronts(pcb, kids=set(), skip={'Q'}, outer=('F.Cu', 'B.Cu'), depth=1.0) == [],
      '1. none of a skipped part (the bus\'s own array)')
check(wc.pin_fronts(pcb, kids=set(), skip=set(), outer=('F.Cu', 'B.Cu'), depth=1.0, parts=13) == [],
      '1. none of a part of fewer pads than `parts` (a passive)')
sq = [make_pad(p.net_id, p.global_x, p.global_y, ref='Q', num=p.pad_number, net_name=p.net_name, size_x=0.3,
               size_y=0.3) for p in pins]
pcb_sq = make_pcb(nets=nets, footprints={'Q': types.SimpleNamespace(reference='Q', pads=sq), 'Z': fps['Z']},
                  segments=[], vias=[], board_info=CU4)
check(wc.pin_fronts(pcb_sq, kids=set(), skip=set(), outer=('F.Cu', 'B.Cu'), depth=1.0) == [],
      '1. none of square pads (an array\'s balls: no row to leave by)')
inner = [make_pad(p.net_id, p.global_x, p.global_y, ref='Q', num=p.pad_number, net_name=p.net_name,
                  size_x=p.size_x, size_y=p.size_y, layers=('In1.Cu',)) for p in pins]
thru = [make_pad(p.net_id, p.global_x, p.global_y, ref='Q', num=p.pad_number, net_name=p.net_name,
                 size_x=p.size_x, size_y=p.size_y, layers=('*.Cu',), drill=0.2, pad_type='thru_hole') for p in pins]
for alt, why in ((inner, 'a pin on an inner layer'), (thru, 'a drilled pin')):
    pc = make_pcb(nets=nets, footprints={'Q': types.SimpleNamespace(reference='Q', pads=alt), 'Z': fps['Z']},
                  segments=[], vias=[], board_info=CU4)
    check(wc.pin_fronts(pc, kids=set(), skip=set(), outer=('F.Cu', 'B.Cu'), depth=1.0) == [], f'1. none of {why}')

# ---- 2. front_hits
FW = [f for f in F if f[2][0] < 8]                 # the west pins' fronts: x 7.7 -> 6.7 at y 9.5, 10.0, 10.5
along = np.array([[u, 7.0, 8.0 + 0.1 * u] for u in range(0, 41)])     # up the west row, 0.7 mm out from it
H = wc.front_hits(along, FW, own=set(), reach=0.2)
check(set(H) == {('Q', 'F.Cu')} and len(H[('Q', 'F.Cu')]) == 3,
      f'2. a route along the row within reach names the part and layer, one front a pin -- {dict(H)}')
lo, hi = min((h[0] for h in H.get(('Q', 'F.Cu'), ())), default=None), max((h[1] for h in H.get(('Q', 'F.Cu'), ())), default=None)
check((lo, hi) == (12.0, 28.0), f'2. ...the stretch of route within reach of the row, its fronts\' half width and '
      f'the reach either side of the outer pins (12..28) -- {lo}..{hi}')
check(not wc.front_hits(along + np.array([0.0, -3.0, 0.0]), FW, own=set(), reach=0.2),
      '2. a route out of reach names none')
check(not wc.front_hits(along, FW, own={'Q'}, reach=0.2), '2. ...nor one whose net has a pad on the part')
check(not wc.front_hits(np.zeros((0, 3)), FW, own=set(), reach=0.2) and not wc.front_hits(along, [], set(), 0.2),
      '2. no route or no front: none')

# ---- 3. rails_before
LANE, RAIL, OTHER = 1, 2, 3
r1 = [make_pad(LANE, 9.5, 10.0, ref='R1', num='1', net_name='LANE', layers=('B.Cu',)),
      make_pad(RAIL, 10.5, 10.0, ref='R1', num='2', net_name='RAIL', layers=('B.Cu',))]
c1 = [make_pad(RAIL, 15.0, 15.0, ref='C1', num='1', net_name='RAIL', layers=('B.Cu',)),
      make_pad(OTHER, 16.0, 15.0, ref='C1', num='2', net_name='OTHER', layers=('B.Cu',))]
u1 = [make_pad(LANE, 10.0, 4.0, ref='U1', num='1', net_name='LANE'),
      make_pad(RAIL, 11.0, 4.0, ref='U1', num='2', net_name='RAIL')]
nets3 = {LANE: make_net(LANE, 'LANE', pads=[r1[0], u1[0]]), RAIL: make_net(RAIL, 'RAIL', pads=[r1[1], c1[0], u1[1]]),
         OTHER: make_net(OTHER, 'OTHER', pads=[c1[1]])}
fps3 = {r: types.SimpleNamespace(reference=r, pads=p) for r, p in (('R1', r1), ('C1', c1), ('U1', u1))}


def board3(zone_layers):
    return make_pcb(nets=nets3, footprints=fps3, segments=[], vias=[], board_info=CU4,
                    zones=[types.SimpleNamespace(net_id=RAIL, layer=L) for L in zone_layers])


got = [f'{p.component_ref}.{p.pad_number}' for p in ft.rails_before(board3(['In1.Cu']), {'U1'}, {'LANE'})]
check(got == ['R1.2'], f'3. the pack\'s rail pad, its rail poured on an inner layer alone; not its lane pad, a part '
      f'with no lane pad, or the bus end\'s pad -- {got}')
check(ft.rails_before(board3(['In1.Cu', 'B.Cu']), {'U1'}, {'LANE'}) == [],
      '3. not a pad whose rail is poured on its own layer (the pour reaches it)')
check(ft.rails_before(board3([]), {'U1'}, {'LANE'}) == [], '3. not a pad of a net poured nowhere')

# ---- 4. lay_rails, on a board on disk
NETS = {1: 'LANE', 2: 'RAIL', 3: 'OTHER'}


def smd(ref, x, y, pads, layer='B.Cu'):
    out = [f'\t(footprint "synth:R" (layer "{layer}") (uuid "fp-{ref}") (at {x} {y})',
           f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "{layer[0]}.SilkS") (uuid "ref-{ref}"))']
    for num, dx, net in pads:
        out.append(f'\t\t(pad "{num}" smd rect (at {dx} 0) (size 0.5 0.6) (layers "{layer}") '
                   f'(net {net} "{NETS[net]}") (uuid "pad-{ref}-{num}"))')
    return out + ['\t)']


def write4(path, walls=(), pour=((1, 1), (19, 1), (19, 19), (1, 19))):
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for i, n in NETS.items()]
    L += smd('U1', 10, 4, [('1', 0, 1), ('2', 1, 2)], layer='F.Cu')
    L += smd('R1', 10, 10, [('1', -0.5, 1), ('2', 0.5, 2)])
    L += smd('C1', 15.5, 15, [('1', -0.5, 2), ('2', 0.5, 3)])
    for i, (x, y) in enumerate(walls):
        L.append(f'\t(via (at {x} {y}) (size 0.25) (drill 0.15) (layers "F.Cu" "B.Cu") (net 3) (uuid "wall-{i}"))')
    L += ['\t(zone (net 2) (net_name "RAIL") (layer "In1.Cu") (uuid "z-rail") (hatch edge 0.5)',
          '\t\t(connect_pads (clearance 0.2)) (min_thickness 0.2) (filled_areas_thickness no)',
          '\t\t(fill (thermal_gap 0.3) (thermal_bridge_width 0.3))',
          '\t\t(polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pour) + '))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "e-{x1}-{y1}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


with tempfile.TemporaryDirectory() as td:
    b = os.path.join(td, 'b.kicad_pcb')
    write4(b)
    out = ft.lay_rails(b, {'U1'}, {'LANE'})
    a = ft._load(b)
    vs = [v for v in a.vias if v.net_id == RAIL]
    ts = [s for s in a.segments if s.net_id == RAIL]
    check(out is not None and out['tied'] == ['R1.2'] and out['left'] == [] and len(vs) == 1 and len(ts) == 1,
          f'4. the pull\'s rail pad given one track and one via of its net -- {out and out["tied"]}, '
          f'{len(vs)} via(s), {len(ts)} track(s)')
    if vs and ts:
        v, t = vs[0], ts[0]
        check(t.layer == 'B.Cu' and {(round(t.start_x, 3), round(t.start_y, 3)), (round(t.end_x, 3), round(t.end_y, 3))}
              == {(10.5, 10.0), (round(v.x, 3), round(v.y, 3))}, '4. ...the track on the pad\'s layer, pad to via')
        check(v.x > 10.75 + 0.125 - 1e-6, f'4. ...the via beside the pad, away from the part\'s lane pad ({v.x:.3f})')
        check(1 <= v.x <= 19 and 1 <= v.y <= 19, '4. ...on its rail\'s pour')
    check(ft.rails_before(a, {'U1'}, {'LANE'}) == [], '4. once tied the pad is no pad of rails_before')
    b2 = os.path.join(td, 'walled.kicad_pcb')
    # (a ring of another net's vias touching one another round the pad: no via of its own fits inside it, beside the
    # pad, and no track crosses it)
    ring = [(round(10.5 + 0.65 * np.cos(t), 3), round(10.0 + 0.65 * np.sin(t), 3))
            for t in np.linspace(0, 2 * np.pi, 19)[:-1]]
    write4(b2, walls=ring)
    before = open(b2).read()
    out2 = ft.lay_rails(b2, {'U1'}, {'LANE'})
    check(out2 is not None and out2['tied'] == [] and out2['left'] == ['R1.2'],
          f'4. walled round by another net\'s vias the pad is named left -- {out2 and out2["left"]}')
    check(open(b2).read() == before, '4. ...and nothing is laid')
    b4 = os.path.join(td, 'far.kicad_pcb')
    write4(b4, pour=((13, 13), (19, 13), (19, 19), (13, 19)))
    out4 = ft.lay_rails(b4, {'U1'}, {'LANE'})
    check(out4 is not None and out4['tied'] == [] and out4['left'] == ['R1.2'],
          f'4. a rail whose pour stands nowhere beside the pad: no via place, the pad named left -- {out4 and out4["left"]}')
    b3 = os.path.join(td, 'none.kicad_pcb')
    write4(b3)
    check(ft.lay_rails(b3, {'U1', 'R1'}, {'LANE'}) is None, '4. no pack, no pad: None')

print(f'{"FAILED: " + str(len(fails)) if fails else "all checks passed"}')
sys.exit(1 if fails else 0)
