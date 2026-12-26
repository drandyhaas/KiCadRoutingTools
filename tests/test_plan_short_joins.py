#!/usr/bin/env python3
"""The route step's plan keeps clear the short joins of the nets it leaves to the search (py_router/plan_together.py
short_joins, plan_routes `joins`).

  python3 tests/test_plan_short_joins.py

A net the plan does not route -- a clearance of its own, a rule's -- is joined by the router's search after every route of
the plan is laid. Two of its pads a short way apart on one layer were joined there along the line between them, and a
route of the plan laid across that line fenced one off the other: the router found no other way, and the net shipped
open. The plan prices such a join's straight way as a lane's copper is priced, so its routes go round it where they
can.

1. two BARE surface pads of a net (no copper of the net on either) within JOIN_MM of each other on one layer are a
   join, at the width the router lays the net at there;
2. two such pads farther apart than JOIN_MM are none;
3. a pad its net's copper already stands on is no end of a join (a ball on its via is joined from the via);
4. two plated holes, which join on any layer, are none;
5. of a net of three pads, the joins are the tree of its shortest ways: two, the long third side left out;
6. a route of the plan with no joins given runs straight between the two pads, across the join's line (the change
   detector for 7);
7. ...and with the join given, it goes round, the join's line left clear, the plan reporting the one join.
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

BAD = []
N = [0]
TRACK = CLEAR = 0.15
STEP = 0.1


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, pads, tracks=(), w=12, h=40):
    """a one-layer board: `pads` [(ref, x, y, net name, 'smd' or 'tht')] (a 0.5 mm square on F.Cu, or a 0.8 mm
    plated hole), `tracks` [(x1, y1, x2, y2, net name)] on F.Cu, the outline (0, 0)-(w, h)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, kind in pads:
        pad = (f'(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask")' if kind == 'smd' else
               f'(pad "1" thru_hole circle (at 0 0) (size 0.8 0.8) (drill 0.4) (layers "*.Cu" "*.Mask")')
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t{pad} (net {nid[net]} "{net}") (uuid "{U()}"))',
              '\t)']
    for x1, y1, x2, y2, net in tracks:
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "F.Cu") (net {nid[net]}) '
                 f'(uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((0, 0), (w, 0)), ((w, 0), (w, h)), ((w, h), (0, h)), ((0, h), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def crosses(legs, a, b):
    """a route's way [(gx, gy, layer)] passes the segment a-b (mm): two of its points either side of the line, between
    the ends"""
    (ax, ay), (bx, by) = a, b
    for way, *_e in legs:
        pts = [(gx * STEP, gy * STEP) for gx, gy, _li in way]
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            s1 = (bx - ax) * (y1 - ay) - (by - ay) * (x1 - ax)
            s2 = (bx - ax) * (y2 - ay) - (by - ay) * (x2 - ax)
            t1 = (x2 - x1) * (ay - y1) - (y2 - y1) * (ax - x1)
            t2 = (x2 - x1) * (by - y1) - (y2 - y1) * (bx - x1)
            if s1 * s2 <= 0 and t1 * t2 < 0:
                return True
    return False


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import plan_together as pt
    cfg = GridRouteConfig(layers=['F.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.5, via_drill=0.3,
                          grid_step=STEP)
    J1, J2 = (5.0, 20.0), (6.6, 20.0)
    b1 = os.path.join(td, 'joins.kicad_pcb')
    board(b1, [('J1', *J1, 'J', 'smd'), ('J2', *J2, 'J', 'smd'),
               ('F1', 2.0, 4.0, 'FAR', 'smd'), ('F2', 2.0, 6.6, 'FAR', 'smd'),
               ('H1', 9.0, 4.0, 'HELD', 'smd'), ('H2', 10.4, 4.0, 'HELD', 'smd'),
               ('T1', 2.0, 34.0, 'THT', 'tht'), ('T2', 3.6, 34.0, 'THT', 'tht'),
               ('K1', 8.0, 30.0, 'TRI', 'smd'), ('K2', 9.8, 30.0, 'TRI', 'smd'), ('K3', 8.9, 30.6, 'TRI', 'smd'),
               ('A1', 5.8, 13.0, 'A', 'smd'), ('A2', 5.8, 27.0, 'A', 'smd')],
          tracks=[(10.4, 4.0, 10.4, 5.5, 'HELD')])
    pcb = quiet(parse_kicad_pcb, b1)
    ids = {n.name: i for i, n in pcb.nets.items()}

    def joins_of(name):
        return pt.short_joins(pcb, cfg, {ids[name]})

    j = joins_of('J')
    check('1. two bare surface pads 1.6 mm apart on one layer are a join, at the net\'s width',
          len(j) == 1 and {j[0][:2], j[0][2:4]} == {J1, J2} and j[0][4] == 'F.Cu' and abs(j[0][5] - TRACK) < 1e-9, j)
    check(f'2. two pads {2.6} mm apart (past JOIN_MM {pt.JOIN_MM}) are none', joins_of('FAR') == [], joins_of('FAR'))
    check('3. a pad its net\'s copper stands on is no end of a join', joins_of('HELD') == [], joins_of('HELD'))
    check('4. two plated holes are none', joins_of('THT') == [], joins_of('THT'))
    k = joins_of('TRI')
    ends = sorted(tuple(sorted((j_[:2], j_[2:4]))) for j_ in k)
    check('5. a net of three pads: the tree of its shortest ways, two joins, the long side left out',
          len(k) == 2 and ((8.0, 30.0), (9.8, 30.0)) not in ends, ends)

    nets = [ids['A']]
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    plain, _r = pt.plan_routes(pcb, cfg, nets, base)
    check('6. with no join given, the route runs between the two pads, across the join\'s line',
          ids['A'] in plain and crosses(plain[ids['A']], J1, J2))
    base = quiet(build_base_obstacle_map, pcb, cfg, nets)
    kept, rep = pt.plan_routes(pcb, cfg, nets, base, joins=joins_of('J'))
    check('7. ...with it given, the route goes round, the line left clear, the plan reporting one join',
          ids['A'] in kept and not crosses(kept[ids['A']], J1, J2) and rep.get('joins') == 1,
          f'joins {rep.get("joins")}, crosses {ids["A"] in kept and crosses(kept[ids["A"]], J1, J2)}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
