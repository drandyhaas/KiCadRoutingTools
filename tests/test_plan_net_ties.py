#!/usr/bin/env python3
"""The route step's plan and net ties: the ground round a tie is open to the nets it joins, to each at its own pad
(py_router/plan_together.py: _tie_ground).

  python3 tests/test_plan_net_ties.py

A net tie draws a bridge of copper between its pads that belongs to no net. The base obstacle map closes it to every net, its pads'
own included, and the router takes it off the map for the time it routes a net the tie joins. The plan read the map as it was built:
every pad of a tie was sealed from its own net. Two nets that end on one had "no way", a supply pad on one was given no via, and the
router searched them after the planned routes had taken the ground. The board is drawn here, four copper layers, its ties as KiCad's
library draws them, and the plan is the route step's own, run in this process.

1. Two nets that end on the two pads of a tie, their other ends on the front and on the back: the plan has a way for both.
2. A supply pad on a tie, its net poured on an inner layer: the plan gives it its via, and the signal on the other pad its route.
3. Four nets on the four pads of a tie whose bridge covers them all: a way for each, on the pads' own layer, with no via.
4. A net that ends on no pad of a tie, its straight way over one: it keeps its clearance from the bridge.
5. A pad beside an area its own part draws, no tie declared, the shortest way past the area's corner: the route keeps its clearance
   from the area. (KiCad lets a tied net touch the bridge, and grades every net against any other drawn copper.)
6. Each cell the plan gives to a net round a tie is closed on the map, is opened by the router's own preparation of the map for that
   net, lies in reach of no other net's copper, planned (C) or not (N), and has none of the tie's other pads nearer to it; and the map
   is as it was built once it has been read.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
import env_knobs                                                         # noqa: E402
import plan_together as pt                                               # noqa: E402
from check_drc import point_to_pad_distance                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402

BAD, N = [], [0]
LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
TRACK = CLEAR = 0.15
STEP = 0.1
VIA, DRILL = 0.5, 0.3
SIGNALS = 'ABCDEIJKL'
TWO, FOUR = ((-0.5, 0), (0.5, 0)), ((-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5), (0.5, 0.5))
TIES = {'T': (10, 10, 'AB', TWO, (-0.5, -0.25, 0.5, 0.25)), 'V': (5, 5, 'DG', TWO, (-0.5, -0.25, 0.5, 0.25)),
        'Q': (15, 15, 'IJKL', FOUR, (-0.75, -0.75, 0.75, 0.75))}         # (x, y, the pads' nets, where they stand, the bridge)
EDGE = (14.0, 4.0, 15.2, 4.6)                                            # (the area E's pad stands beside: its corners)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write(path):
    """a 20 x 20 mm board: the ties TIES on the front, each net's other pad somewhere else, B's on the back, the supply G poured on an
    inner layer; C's two pads above and below the first tie, one close to its bridge; a net N of one pad close to the second tie's; and a
    part that draws an area and declares no tie, E's pad at its edge"""
    U = lambda: str(uuid.uuid4())                                        # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(SIGNALS + 'GN')}
    pad = lambda num, x, y, net, layer='F.Cu', shape='circle', w=0.5, h=0.5: (                                 # noqa: E731
        f'\t\t(pad "{num}" smd {shape} (at {x} {y}) (size {w} {h}) (layers "{layer}") (net {nid[net]} "{net}") (uuid "{U()}"))')
    area = lambda x0, y0, x1, y1: (                                      # noqa: E731
        f'\t\t(fp_poly (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1})) (stroke (width 0) (type solid)) (fill yes)'
        f' (layer "F.Cu") (uuid "{U()}"))')
    part = lambda ref, x, y, its, layer='F.Cu': [                        # noqa: E731
        f'\t(footprint "synth:P" (layer "{layer}") (uuid "{U()}") (at {x} {y})',
        f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}")'
        f' (effects (font (size 0.5 0.5) (thickness 0.08))))',
        *its, '\t)']
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, (x, y, nets, at, bridge) in TIES.items():
        L += part(ref, x, y, ['\t\t(net_tie_pad_groups "' + ', '.join(str(k + 1) for k in range(len(at))) + '")', area(*bridge),
                              *(pad(k + 1, px, py, n) for k, (n, (px, py)) in enumerate(zip(nets, at)))])
    L += part('M', *EDGE[:2], [area(0, 0, EDGE[2] - EDGE[0], EDGE[3] - EDGE[1]), pad(1, 0.1, 0.95, 'E', shape='rect', w=0.2, h=0.7)])
    for net, *its in (('A', (4, 10)), ('B', (16, 10)), ('C', (10, 9.2), (10, 13)), ('D', (2, 5)), ('E', (12.5, 2.5)), ('G', (17.5, 7)),
                      ('I', (12.5, 13.5)), ('J', (17.5, 12.5)), ('K', (12.5, 17.5)), ('L', (17.5, 17.5)), ('N', (6.2, 5))):
        layer = 'B.Cu' if net == 'B' else 'F.Cu'
        for k, (x, y) in enumerate(its):
            L += part(f'{net}{k}', x, y, [pad(1, 0, 0, net, layer)], layer)
    L += [f'\t(zone (net {nid["G"]}) (net_name "G") (layer "In1.Cu") (uuid "{U()}") (hatch edge 0.5)',
          f'\t\t(connect_pads yes (clearance {CLEAR}))', '\t\t(min_thickness 0.2) (filled_areas_thickness no)',
          '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))',
          '\t\t(polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5)))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(L + [')']) + '\n')


@contextlib.contextmanager
def planning():
    """the plan switched on, with the supply pads' vias; every other of its knobs as a fresh run has it; and nothing printed"""
    old = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_PLAN')}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1', 'KICAD_PLAN_TAPS': '1'})
    env_knobs.refresh()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            yield
    finally:
        for k in [k for k in os.environ if k.startswith('KICAD_PLAN')]:
            os.environ.pop(k)
        os.environ.update(old)
        env_knobs.refresh()


def off(result, x0, y0, x1, y1):
    """how far the front's copper of a planned `result` stays from an area drawn there"""
    pts = [(s.start_x + (s.end_x - s.start_x) * k / 100, s.start_y + (s.end_y - s.start_y) * k / 100, s.width / 2)
           for s in result['new_segments'] if s.layer == 'F.Cu' for k in range(101)] + [(v.x, v.y, v.size / 2) for v in result['new_vias']]
    return min((math.hypot(max(x0 - x, x - x1, 0), max(y0 - y, y - y1, 0)) - r for x, y, r in pts), default=0.0)


def main():
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        write(path)
        cfg = GridRouteConfig(layers=list(LAYERS), clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL, grid_step=STEP)
        with planning():
            pcb = parse_kicad_pcb(path)
            ids = {n.name: i for i, n in pcb.nets.items() if n.name}
            planned = [ids[n] for n in SIGNALS + 'G']
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in SIGNALS], tap_ids=planned)
        none = {'new_segments': [], 'new_vias': []}
        whole = {n: (getattr(cfg, '_planned_routes', None) or {}).get(ids[n]) for n in SIGNALS}
        got = {n: r or none for n, r in whole.items()}
        left = f'no whole way: {[n for n in SIGNALS if not whole[n]]}'
        check('0. each bridge is read as its part\'s copper, of no net',
              {s.owner_ref for s in pcb.segments if s.graphic and not s.net_id} == {*TIES, 'M'})
        check('1. a way for both nets that end on a tie, the one that changes sides by a via',
              whole['A'] and whole['B'] and got['B']['new_vias'], left)
        taps = {t['tap']: t for t in getattr(cfg, '_planned_taps', None) or ()}
        check('2. the supply pad on a tie is given its via, and the signal on its other pad its route',
              whole['D'] and (taps.get('G at V.2') or none)['new_vias'], f'supply pads given one: {sorted(taps)}; {left}')
        check('3. a way for each of the four nets on the pads of one tie, with no via',
              all(whole[n] and not got[n]['new_vias'] for n in 'IJKL'), f'{left}; vias: { {n: len(got[n]["new_vias"]) for n in "IJKL"} }')
        x, y, *_its, (x0, y0, x1, y1) = TIES['T']
        near = off(got['C'], x + x0, y + y0, x + x1, y + y1)
        check('4. the net that ends on no pad of the tie keeps its clearance from the bridge', whole['C'] and near >= CLEAR - 1e-6,
              f'{near:.3f} mm')
        near = off(got['E'], *EDGE)
        check('5. so does a pad\'s net from the area its own part draws beside it, no tie declared', whole['E'] and near >= CLEAR - 1e-6,
              f'{near:.3f} mm')

        # 6. the ground itself
        from routing_context import prepare_obstacles_inplace, restore_obstacles_inplace
        n = int(20 / STEP) + 1
        with planning():
            base = pt.plan_base(pcb, cfg, planned, {})
            built = base.content_digest()
            pt.plan_small(pcb, cfg, planned, {})                         # (a second map, as the run makes one: the board holds ITS records)
            own = pt._paint(pcb, set(planned), list(LAYERS), TRACK, CLEAR, STEP, 0, 0, n, n, axis_steps=True)
            shut = pt._base_blocked(base, range(4), 4, 0, 0, n, n)[0]
            ground = pt._tie_ground(base, pcb, own, shut, range(4), STEP, 0, 0)
            read = base.content_digest()
            pt.plan_base(pcb, cfg, planned, {})
            opened = set()
            for net in set(ground.values()):
                _stubs, held = prepare_obstacles_inplace(base, pcb, cfg, net, [], [], {}, {L: i for i, L in enumerate(LAYERS)}, {})
                opened |= {(u, net) for u, its in ground.items() if its == net and not base.is_blocked(u[2], u[1], u[0])}
                restore_obstacles_inplace(base, net, {}, held)
        on = {ids[name]: ref for ref, tie in TIES.items() for name in tie[2]}
        nearest = lambda u, i: min(pcb.footprints[on[i]].pads,           # noqa: E731
                                   key=lambda q: point_to_pad_distance(u[2] * STEP, u[1] * STEP, q)).net_id
        check('6. every net on a tie has ground there, and no other net', set(ground.values()) == set(on))
        check('6. ...closed on the map, opened by the router for that net, in reach of no other\'s copper and nearest to its pad',
              opened == set(ground.items()) and all(shut[u] and own[u] in (0, i) and nearest(u, i) == i for u, i in ground.items()),
              f'{len(ground)} cells, {len(opened)} opened by the router')
        check('6. the map is as it was built once read', built == read == base.content_digest())
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold')
    sys.exit(1 if BAD else 0)


if __name__ == '__main__':
    main()
