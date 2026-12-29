#!/usr/bin/env python3
"""The pours of a board named once, and what a cut pour costs (awx/pours.py; route_bus.supply_islands reads its list).

  python3 tests/test_622_pours_named_once.py

The step's questions about its pours read a list that left each layer's background pour out -- it was made for a rule
that kept runs out of a pour's outline, where a background's is the whole layer. And "before the step" was the board
without the step's signals: a pour cut by another supply's via, laid by the step, read as cut before it.

1. pours_of: every net's pour on every copper layer, a background too; no teardrop, no pour of another layer;
2. kind_of: the background, an island in it, a pour alone on its layer;
3. route_bus.supply_islands: the island with a ball and a load inside, and not the background around it;
4. cost_of: a pour in two pieces, three loads on the smaller -- their number, the widest track it hangs by; a pour of
   the net on another layer, through vias, joins the two, and so do fills that touch: no cost; no track: joined to none;
   a pad whose copper runs on to the larger piece hangs on neither;
5. cut_pours: the board handed on against the step's INPUT, a pour cut there already told apart; without KiCad, why;
6. the count is written in the step's summary and read by no grade.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d_ in ('awx', 'py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, d_))
import kicad_exact_fill as kf  # noqa: E402
import kicad_parser  # noqa: E402
import route_bus as rb  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(ok, msg):
    print(('ok   ' if ok else 'FAIL ') + msg)
    if not ok:
        fails.append(msg)


try:
    import pours
except ImportError:
    print('FAIL: awx/pours.py: the pours named once -- no such list')
    sys.exit(1)

CU = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
INFO = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'}, copper_layers=CU,
                 board_bounds=(0.0, 0.0, 40.0, 20.0))
P, Q, G = 1, 2, 3
NAME = {P: 'RAIL', Q: 'OTHER', G: 'GND'}
box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]       # noqa: E731


def zone(net, layer, ring, priority=0, **more):
    return types.SimpleNamespace(net_id=net, net_name=NAME[net], layer=layer, polygon=ring, priority=priority, **more)


# ---- 1, 2, 3: the list, the kinds, the supply islands
balls = [make_pad(P if (i, j) == (2, 2) else Q if (i, j) == (0, 0) else 10 + 8 * i + j, 10 + 0.65 * i, 7.5 + 0.65 * j,
                  ref='U1', num=f'{"ABCDEFGH"[j]}{i + 1}', net_name='RAIL' if (i, j) == (2, 2) else 'OTHER'
                  if (i, j) == (0, 0) else f'S{i}{j}', size_x=0.3, size_y=0.3, shape='circle')
         for i in range(8) for j in range(8)]
cap = make_pad(P, 17.0, 9.6, ref='C1', num='1', net_name='RAIL', size_x=0.5, size_y=0.5)
nets = {i: make_net(i, n, pads=[p for p in balls + [cap] if p.net_id == i]) for i, n in NAME.items()}
nets.update({p.net_id: make_net(p.net_id, p.net_name, pads=[p]) for p in balls if p.net_id not in nets})
Z = dict(back=zone(Q, 'In2.Cu', box(0, 0, 40, 20)), island=zone(P, 'In2.Cu', box(9, 7, 18, 13), 3),
         alone=zone(G, 'In1.Cu', box(0, 0, 40, 20)), outer=zone(P, 'F.Cu', box(20, 2, 22, 4)),
         drop=zone(P, 'F.Cu', box(20, 6, 20.2, 6.2), 9, teardrop=True), mask=zone(P, 'F.Mask', box(1, 1, 2, 2)))
fps = {'U1': types.SimpleNamespace(reference='U1', footprint_name='BGA-64', pads=balls, x=11.6, y=9.6, rotation=0.0,
                                   layer='F.Cu'),
       'C1': types.SimpleNamespace(reference='C1', footprint_name='C_0402', pads=[cap], x=17.0, y=9.6, rotation=0.0,
                                   layer='F.Cu')}
b1 = make_pcb(nets=nets, footprints=fps, board_info=INFO, zones=list(Z.values()),
              pads_by_net={i: list(n.pads) for i, n in nets.items()})
got = {id(z) for zs in pours.pours_of(b1).values() for z in zs}
check(got == {id(Z[k]) for k in ('back', 'island', 'alone', 'outer')},
      '1. every net\'s pour on a copper layer, the background too; no teardrop, no mask')
kinds = {k: pours.kind_of(b1, Z[k]) for k in ('back', 'island', 'alone')}
check(kinds == {'back': 'background', 'island': 'island', 'alone': 'alone'}, f'2. what each is on its layer -- {kinds}')
if not rb.is_array(fps['U1']):
    print('BROKEN TEST: U1 should read as a ball array')
    sys.exit(2)
isl = [(L, n) for L, n, _poly, _box in rb.supply_islands(b1)]
check(isl == [('In2.Cu', P)], f'3. the supply islands: the rail\'s, not the background round it -- {isl}')

# ---- 4: what a cut costs
BIG, SMALL = box(0, 0, 20, 20), box(24, 8, 28, 12)


def board(strap=0.1, more=(), loads=3):
    """the rail's pour on In2 in two pieces, a via in each; `loads` pads on F.Cu joined to the smaller's via, one more
    whose track runs on from the smaller's via to the larger's on B.Cu, `strap` wide (None: no such track)"""
    vias = [make_via(10.0, 10.0, net_id=P, size=0.45, drill=0.2), make_via(26.0, 10.0, net_id=P, size=0.45, drill=0.2),
            make_via(27.0, 11.0, net_id=P, size=0.45, drill=0.2)] + list(more)
    pads = [make_pad(P, 26.0 + i, 14.0, ref=f'C{i}', num='1', net_name='RAIL', size_x=0.5, size_y=0.5)
            for i in range(loads)]
    segs = [make_seg(27.0, 11.0, p.global_x, p.global_y, net_id=P, layer='F.Cu', width=0.1) for p in pads]
    if strap:
        tap = make_pad(P, 18.0, 10.0, ref='R1', num='1', net_name='RAIL', size_x=0.5, size_y=0.5, layers=['B.Cu'])
        pads.append(tap)
        segs += [make_seg(26.0, 10.0, 18.0, 10.0, net_id=P, layer='B.Cu', width=strap),
                 make_seg(18.0, 10.0, 10.0, 10.0, net_id=P, layer='B.Cu', width=strap)]
    f = {p.component_ref: types.SimpleNamespace(reference=p.component_ref, pads=[p]) for p in pads}
    return make_pcb(nets={P: make_net(P, 'RAIL', pads=pads)}, footprints=f, segments=segs, vias=vias, board_info=INFO,
                    zones=[zone(P, 'In2.Cu', box(0, 0, 40, 20))], pads_by_net={P: pads})


two = [('In2.Cu', BIG), ('In2.Cu', SMALL)]
import pour_cost  # noqa: E402  (py_router's)
check(pours.cost_of is pour_cost.cost_of and pours.pieces_of is pour_cost.pieces_of,
      '4. the pieces of a pour and what they hang by are asked where the finishing step asks (pour_cost)')
cost = pours.cost_of(board(), P, two)
check(cost is not None and [(p['area'], p['vias'], p['loads'], p['hangs_by']) for p in cost]
      == [(400.0, 1, 0, None), (16.0, 2, 3, 0.1)],
      f'4. two pieces, three loads on the smaller, by a track of 0.1; the tap on the strap hangs on neither -- {cost}')
check(pours.cost_of(board(strap=0.3), P, two)[1]['hangs_by'] == 0.3, '4. ...by the track that joins it, 0.3 wide')
check(pours.cost_of(board(strap=None), P, two)[1]['hangs_by'] is None, '4. ...joined by no track')
check(pours.cost_of(board(), P, two + [('In1.Cu', box(0, 0, 40, 20))]) is None,
      '4. the net\'s pour on another layer joins the two through their vias: no cost')
check(pours.cost_of(board(), P, [('In2.Cu', BIG), ('In2.Cu', box(20, 8, 28, 12))]) is None,
      '4. two fills that touch are one: no cost')

# ---- 5: against the step's input
file = {'out': board(), 'in': board(strap=None, loads=0)}
FILL = {'out': {('RAIL', 'In2.Cu'): [BIG, SMALL]}, 'in': {('RAIL', 'In2.Cu'): [box(0, 0, 40, 20)]}}
saved = kf.refill_islands_ex, kicad_parser.parse_kicad_pcb
kicad_parser.parse_kicad_pcb = lambda p: file[p]
try:
    kf.refill_islands_ex = lambda p: (FILL[p], None)
    cuts, why = pours.cut_pours('out', 'in')
    check(why is None and [(c['net'], c['before'], len(c['pieces']), c['kinds']) for c in cuts]
          == [('RAIL', 1, 2, {'In2.Cu': 'alone'})], f'5. a pour whole on the input, in two after the step -- {cuts}')
    line = pours.said(cuts[0]) if cuts else ''
    check('RAIL' in line and '2 pieces' in line and '16 mm2' in line and '0.1 mm' in line, f'5. ...said: {line}')
    FILL['in'] = FILL['out']
    check(pours.cut_pours('out', 'in') == ([], None), '5. in as many pieces on the input: not the step\'s')
    kf.refill_islands_ex = lambda p: (None, types.SimpleNamespace(reason='no KiCad'))
    check(pours.cut_pours('out', 'in') == (None, 'no KiCad'), '5. with no KiCad to pour with, why it was not counted')
finally:
    kf.refill_islands_ex, kicad_parser.parse_kicad_pcb = saved

# ---- 6: said, and read by no grade
src = open(os.path.join(ROOT, 'awx', 'route_bus.py'), encoding='utf-8').read()
check(src.count('cut_pours(out, board)') == 1 and src.count('pours_cut') == 1,
      '6. counted once, on the board handed on, written in the summary and read back nowhere')
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
