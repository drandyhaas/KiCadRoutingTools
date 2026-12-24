#!/usr/bin/env python3
"""The bus step's walls test reads a pad left in a POCKET of its layer as walled in (awx/route_bus._pocketed, asked
by walled_grade and walls_made of the pads beside the arrays, and by route_lanes.lift_walls' checks).

  python3 tests/test_622_pocket_pads.py

Two capacitors side by side, a rail's pads of the two side by side and the ground's beside them, the bus's copper
round the spot: a ring on their own layer and lanes packed across it on every other layer, no via site left inside
the ring. The cage test (_caged_on) takes any copper of a pad's net it reaches for the rest of its net, so each pad
reaches its neighbour of its net and reads free -- and a poured net's pad (the ground's) asks that test alone. Both
nets then ship open.

1. witness: the cage test reads each pad free (it reaches its neighbour of its net);
2. walls_made (pads=True): the four named walled in by the step, each with a bus net whose copper taken away frees
   it; none with the ring open, none where the pads are not asked;
3. _pocketed: each of the four pads, the other bare pads of its net lifted, is caged;
4. not walled with the ring open on one side (a way out on its layer), nor with room for a via inside the ring on
   every layer (a via site), nor on the board before the bus's copper, nor with the lanes across alone;
5. a net whose other pads all stand bare in the pad's view may close there: not asked (the cage test's own question);
   a neighbour joined by copper of its net is copper that reaches on, as the cage test reads it;
6. the lay's remedy (route_lanes.lift_walls), on a two-layer board: the capacitors in a ring of fixed copper whose
   east side is a laid lane (L0), the back sheeted with fixed copper but for a channel from under the ring out of
   the sheet, which a second laid lane (L1) fills. L0 taken away frees the pads (walls_made's lane) by way of a via
   site east of the ring, millimetres off, which a stand-in route_lane cannot route the lanes round. THE VIA PLACE
   THE PAD HAD BEFORE THE LANES, the channel's end under the ring, is tried first: L1 on it lifted and routed again
   elsewhere, the pads out of their pocket, said so, and L0 never lifted. Without that try (the capacitors parts of
   the bus, whose pocket is not asked) the remedy leaves them walled, as before.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
os.environ.pop('AWX_RULES', None)
import route_bus as rb  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


CU4 = BoardInfo(layers={}, copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 20.0, 20.0))
RAIL, GND, B1 = 1, 2, 3                 # the bus's nets: B1 (the ring), 4.. (the lanes across)
INNER = ['In1.Cu', 'In2.Cu', 'B.Cu']


def board(ring=True, ring_open=False, via_room=False, bus=True, rail_far=True, joined=False):
    """the two capacitors C1 (y 10.0) and C2 (y 10.6): pad 1 the rail at x 10.0, pad 2 the ground at x 10.5, 0.3 mm
    square on F.Cu; U1 far off holds each net's other pad. The bus: a ring of B1 round the capacitors on F.Cu, and
    lanes across the spot on every inner layer, 0.1 wide every 0.2 mm"""
    pads = {'C1': [make_pad(RAIL, 10.0, 10.0, ref='C1', num='1', net_name='RAIL', size_x=0.3, size_y=0.3),
                   make_pad(GND, 10.5, 10.0, ref='C1', num='2', net_name='GND', size_x=0.3, size_y=0.3)],
            'C2': [make_pad(RAIL, 10.0, 10.6, ref='C2', num='1', net_name='RAIL', size_x=0.3, size_y=0.3),
                   make_pad(GND, 10.5, 10.6, ref='C2', num='2', net_name='GND', size_x=0.3, size_y=0.3)],
            'U1': [make_pad(RAIL, 3.0, 3.0, ref='U1', num='1', net_name='RAIL'),
                   make_pad(GND, 3.0, 4.0, ref='U1', num='2', net_name='GND')]}
    if not rail_far:
        pads['U1'] = pads['U1'][1:]
    segs, vias, nets = [], [], {RAIL: make_net(RAIL, 'RAIL', pads=[]), GND: make_net(GND, 'GND', pads=[])}
    if bus:
        x0, y0, x1, y1 = 9.55, 9.55, 10.95, 11.65
        sides = [((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)), ((x0, y0), (x0, y1))]
        if not ring_open:
            sides.append(((x1, y0), (x1, y1)))
        if ring:
            segs += [make_seg(a[0], a[1], b[0], b[1], net_id=B1, layer='F.Cu', width=0.1) for a, b in sides]
        n = B1 + 1
        for k in range(16):
            y = round(9.0 + 0.2 * k, 3)
            if via_room and 10.9 < y < 11.5:
                continue
            for L in INNER:
                segs.append(make_seg(8.0, y, 13.0, y, net_id=n, layer=L, width=0.1))
            n += 1
        for i in range(B1, n):
            nets[i] = make_net(i, f'B{i}', pads=[])
    if joined:
        segs.append(make_seg(10.0, 10.6, 10.0, 11.0, net_id=RAIL, layer='F.Cu', width=0.1))
        vias.append(make_via(10.0, 11.0, net_id=RAIL, size=0.25, drill=0.15))
    fps = {r: types.SimpleNamespace(reference=r, pads=ps) for r, ps in pads.items()}
    for ps in pads.values():
        for p in ps:
            nets[p.net_id].pads.append(p)
    return make_pcb(nets=nets, footprints=fps, segments=segs, vias=vias, board_info=CU4)


CAPS = {'C1': ['1', '2'], 'C2': ['1', '2']}
FOUR = ['C1.1', 'C1.2', 'C2.1', 'C2.2']


def bus_of(pcb):
    return {i for i in pcb.nets if i >= B1}


pcb = board()
rung = rb._cage_rung(pcb)
fixed = bus_of(pcb)

# ---- 1. witness: the cage test reads each pad free
caged = rb._caged_on(pcb, CAPS, fixed, rung, grid=False)
check(caged == [], f'1. witness: the cage test reads every pad free, each reaching its neighbour of its net -- {caged}')
lifted = rb._caged_on(pcb, {'C1': ['1']}, fixed, rung, grid=False)
check(lifted == [], '1. ...the rail pad too, whose net has a pad far off (its far test is not asked: free in its view)')

# ---- 2. walls_made
proj = os.path.join(ROOT, 'tests', 'no_such_board.kicad_pcb')       # (no project beside it: nothing protected)
before, after = board(bus=False), board()
names = sorted(n.name for i, n in after.nets.items() if i >= B1)
made = rb.walls_made(before, after, ['U1'], names, names, project=proj, pads=True, grid=False)
check(sorted(made) == FOUR, f'2. walls_made names the four walled in by the step -- {sorted(made)}')
check(all(made.get(k) and set(made[k]) <= set(names) for k in FOUR),
      f'2. ...each with bus nets whose copper taken away frees it -- {made}')
check(rb.walls_made(before, board(ring_open=True), ['U1'], names, names, project=proj, pads=True, grid=False) == {},
      '2. none with the ring open')
check(rb.walls_made(before, after, ['U1'], names, names, project=proj, pads=False, grid=False) == {},
      '2. none where the pads are not asked (a fanout\'s check: the arrays\' balls alone)')

pocketed = getattr(rb, '_pocketed', None)
check(pocketed is not None, '3. route_bus._pocketed: the cage test asked with the other bare pads of a pad\'s net lifted')
if pocketed is None:
    print(f'FAILED: {len(fails)}')
    sys.exit(1)
# ---- 3. _pocketed
got = rb._pocketed(pcb, CAPS, fixed, rung)
check(sorted(got) == FOUR, f'3. each of the four pads, its neighbour of its net lifted, is in a pocket -- {got}')

# ---- 4. not walled: a way out, a via site, the board before the bus
got = rb._pocketed(board(ring_open=True), CAPS, fixed, rung)
check(got == [], f'4. the ring open on one side: a way out on its layer, none in a pocket -- {got}')
got = rb._pocketed(board(via_room=True), CAPS, fixed, rung)
check(got == [], f'4. room for a via inside the ring on every layer: a via site, none in a pocket -- {got}')
got = rb._pocketed(board(bus=False), CAPS, set(), rung)
check(got == [], f'4. the board before the bus\'s copper: none in a pocket -- {got}')
got = rb._pocketed(board(ring=False), CAPS, fixed, rung)
check(got == [], f'4. no ring, the lanes across on the other layers alone: none in a pocket -- {got}')

# ---- 5. not asked: a net that may close in the view; copper that reaches on
got = rb._pocketed(board(rail_far=False), CAPS, fixed, rung)
check(sorted(got) == ['C1.2', 'C2.2'], f'5. a rail whose other pads all stand bare in the view: not asked (the '
      f'ground\'s pads still are) -- {got}')
got = rb._pocketed(board(joined=True), CAPS, fixed, rung)
check('C1.1' not in got and 'C1.2' in got,
      f'5. a neighbour joined by copper of its net (a track to a via) is copper that reaches on -- {got}')


# ---- 6. the lay's remedy: the via place the pad had before the lanes
import contextlib  # noqa: E402
import io  # noqa: E402
import shutil  # noqa: E402
import tempfile  # noqa: E402
import route_lanes as rl  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402

NETS6 = ['', 'L0', 'L1', 'W0', 'RAIL', 'GND']
HEAD6 = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
         '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
         '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) (39 "F.Mask" user) '
         '(38 "B.Mask" user) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))')
EDGE6 = ('  (gr_rect (start 0 0) (end 50 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
         '(fill none) (uuid "edge"))')


def fp6(ref, x, y, pads, size=0.3):
    body = '\n'.join(f'    (pad "{num}" smd rect (at {dx} {dy}) (size {size} {size}) (layers "F.Cu" "F.Mask") '
                     f'(net {net} "{NETS6[net]}") (uuid "p-{ref}-{num}"))' for num, dx, dy, net in pads)
    return (f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n{body}\n  )')


def seg6(x1, y1, x2, y2, net, layer, uid):
    return (f'  (segment (start {x1} {y1}) (end {x2} {y2}) (width 0.1) (layer "{layer}") (net {net}) '
            f'(uuid "{uid}"))')


def bench6():
    """W0 (fixed, the bus's): a ring on F.Cu round the capacitors but its east side, and a sheet across the back
    with a channel in it from under the ring out past its west end (two of its tracks stop short there)"""
    out = [seg6(19.1, 19.4, 20.95, 19.4, 3, 'F.Cu', 'r-n'), seg6(19.1, 19.4, 19.1, 22.0, 3, 'F.Cu', 'r-w'),
           seg6(19.1, 22.0, 20.95, 22.0, 3, 'F.Cu', 'r-s')]
    for k in range(21):
        y = round(18.0 + 0.25 * k, 3)
        if y in (21.25, 21.5):
            out.append(seg6(19.9, y, 21.6, y, 3, 'B.Cu', f's{k}b'))
        else:
            out.append(seg6(17.0, y, 21.6, y, 3, 'B.Cu', f's{k}'))
    return out


LANES6 = [seg6(20.95, 19.4, 20.95, 22.0, 1, 'F.Cu', 'l0'),          # L0: the ring's east side
          seg6(17.5, 21.375, 19.8, 21.375, 2, 'B.Cu', 'l1')]       # L1: along the channel, to its end under the ring


def board6(lanes):
    items = [fp6('U1', 5, 5, [('1', 0, 0, 1), ('2', 1, 0, 2)], size=0.5),
             fp6('C1', 20.25, 20.0, [('1', -0.25, 0, 4), ('2', 0.25, 0, 5)]),
             fp6('C2', 20.25, 20.6, [('1', -0.25, 0, 4), ('2', 0.25, 0, 5)]),
             fp6('R1', 40, 30, [('1', 0, 0, 4), ('2', 1, 0, 5)], size=0.5)] + bench6() + lanes
    return HEAD6 + '\n' + '\n'.join([f'  (net {i} "{nm}")' for i, nm in enumerate(NETS6)] + items + [EDGE6]) + '\n)\n'


def lift6(refs_dest):
    """lift_walls of the lay of L0 and L1 on board6, the stand-in route_lane refusing a via site east of the ring and
    laying a lane it routes again far off: (the pocket after, what it said, the stand-in's calls)"""
    tmp = tempfile.mkdtemp()
    try:
        path = os.path.join(tmp, 'laid.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(board6(LANES6))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb6 = parse_kicad_pcb(path)
        calls = []

        class Lanes:
            members = ['L0', 'L1']

            def virtual_of(self, later):
                return []

            def virtual_vias_of(self, later):
                return []

            def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
                sites = [tuple(v[:2]) for v in (virt_vias or [])]
                calls.append((nm, sites))
                if any(x > 21.5 for x, _y in sites):
                    return None             # (no room round a site past the ring's east side)
                net = 1 if nm == 'L0' else 2
                new = [Segment(start_x=30.0, start_y=25.0 + net, end_x=31.0, end_y=25.0 + net, width=0.1,
                               layer='B.Cu', net_id=net)]
                ctx.pcb.segments.extend(new)
                return new, []
        lanes = {nm: [s for s in pcb6.segments if s.net_id == i] for i, nm in ((1, 'L0'), (2, 'L1'))}
        ctx = types.SimpleNamespace(pcb=pcb6, src_ref={'L0': 'U1', 'L1': 'U1'})
        laid = {nm: (Lanes(), list(ss), []) for nm, ss in lanes.items()}
        base_s = [s for s in pcb6.segments if s.net_id not in (1, 2)]
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rl.lift_walls(ctx, laid, {'L0', 'L1'}, path, ['L0', 'L1', 'W0'], refs_dest, base_s, list(pcb6.vias))
        fx = rb._fixed_nets(ctx.pcb, path, ['L0', 'L1', 'W0'])
        left_ = rb._pocketed(ctx.pcb, CAPS, fx, rb._cage_rung(ctx.pcb))
        return left_, out.getvalue(), calls
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


with tempfile.TemporaryDirectory() as td6:
    p6 = os.path.join(td6, 'b.kicad_pcb')
    with open(p6, 'w', encoding='utf-8') as f6:
        f6.write(board6(LANES6))
    with contextlib.redirect_stdout(io.StringIO()):
        laid6 = parse_kicad_pcb(p6)
    fx6 = rb._fixed_nets(laid6, p6, ['L0', 'L1', 'W0'])
    got = rb._pocketed(laid6, CAPS, fx6, rb._cage_rung(laid6))
    check(sorted(got) == FOUR, f'6. (the fixture) the four pads in a pocket as laid -- {got}')
left6, said6, calls6 = lift6('U1')
check(bool(calls6) and calls6[0][0] == 'L1' and calls6[0][1] and all(x < 21.5 for x, _y in calls6[0][1]),
      f'6. L1 routed again first, round the channel\'s end -- the via place the pad had before the lanes -- '
      f'{calls6[:2]}')
check(not any(nm == 'L0' for nm, _st in calls6), f'6. ...and L0, walls_made\'s lane, never lifted -- {calls6}')
check('on a via place it had before the lanes' in said6 and 'L1' in said6,
      f'6. ...kept, and said so -- {said6.strip()[:300]}')
check(left6 == [], f'6. the four pads out of their pocket -- {left6}')
left6b, said6b, _c = lift6('U1+C1+C2')
check(sorted(left6b) == FOUR and 'on a via place it had before the lanes' not in said6b,
      f'6. witness: the capacitors the bus\'s own parts (no pocket asked of them), no such try, the pads left in '
      f'their pocket -- {left6b}')

print(f'{"FAILED: " + str(len(fails)) if fails else "all checks passed"}')
sys.exit(1 if fails else 0)
