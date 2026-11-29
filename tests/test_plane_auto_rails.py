#!/usr/bin/env python3
"""route_planes --auto-rails and --islands-at-loads (py_router/route_planes.py), wx-free.

  python3 tests/test_plane_auto_rails.py

AUTO RAILS: a plan names the nets it pours. A net it does not name that feeds six or more balls of one ball grid
array is a rail all the same, and with no pour every one of those balls needs a track of its own out of the array.
With the option such a net joins a layer of the call that several supplies share -- the one where its balls' area
holds the fewest pads of that layer's other nets.

ISLANDS AT LOADS: on a shared layer every cluster of a net's pads got an island, and the clusters a corridor between
them. A pad or two far from the net's loads then drew a corridor across the layer -- over the area another part's
rails needed. With the option a cluster of fewer than three SMALL pads gets no island and no corridor; the route step
joins it by a track.

 1. _auto_rails: a net with six balls on an array, no pour and no name in the call joins the shared supply layer
    with the fewest other pads under its balls;
 2. ...a net with five balls, a ground, a net the call names and a net the board already pours are no rails;
 3. ...a call with no layer that several supplies share adds none (a layer shared with a ground is not one);
 4. _small_pads: a net's pads under the size bar, by place; a ground has none;
 5. _reach_and_sheet without the option: the far pair of pads has its island and the corridor to it;
 6. ...with it, the pair being small pads: no island there, no corridor, the loads' island as before;
 7. ...with it, the pair being LARGE pads: island and corridor stay;
 8. ...with it, a net whose ONLY cluster is such a pair keeps that island;
 9. a packing trial takes no rails of its own (plane_packing.PACK_OWN_ARGS);
10. end to end: route_planes.py with both options pours a shared layer.
"""
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from shapely.geometry import Point, Polygon, box  # noqa: E402

import plane_packing  # noqa: E402
import route_planes as rp  # noqa: E402
from plane_zone_geometry import voronoi_cells  # noqa: E402
from synth import make_net, make_pad  # noqa: E402

n_ok = n_all = 0


def check(ok, what):
    global n_ok, n_all
    n_all += 1
    n_ok += bool(ok)
    print(('ok   ' if ok else 'FAIL ') + what)


# ---- a board: one 8 x 8 array at (40, 30), pitch 1 mm, and supplies spread over a 100 x 60 mm board
NETS = {}


def net(name):
    if name not in NETS:
        NETS[name] = make_net(len(NETS) + 1, name)
    return NETS[name]


def add(name, x, y, ref='C1', size=0.5, **kw):
    n = net(name)
    p = make_pad(n.net_id, x, y, ref=ref, net_name=name, size_x=size, size_y=size, **kw)
    n.pads.append(p)
    return p


BALLS = {}
for k in range(6):
    BALLS[(1 + k, 3)] = 'RAIL'          # six balls in a row: a rail
for k in range(5):
    BALLS[(1 + k, 5)] = 'FEW'           # five: not one
for k in range(6):
    BALLS[(1 + k, 1)] = 'GND'           # a ground
    BALLS[(1 + k, 6)] = 'POURED'        # the board pours it already
    BALLS[(1 + k, 0)] = 'VA'            # the call names it
array = []
for i in range(8):
    for j in range(8):
        name = BALLS.get((i, j), f'SIG{i}_{j}')
        array.append(add(name, 40.0 + i, 30.0 + j, ref='U1', size=0.4, shape='circle', local_x=float(i),
                         local_y=float(j)))
# VA and VC board-wide (each its layer's background); VB right under the rail's balls, VD far from the array
for x in range(5, 100, 10):
    for y in range(5, 60, 10):
        add('VA', float(x), float(y))
        add('VC', float(x) + 2.0, float(y) + 2.0)
for k in range(4):
    add('VB', 41.5 + k, 33.4)
    add('VD', 90.0 + k, 50.0)
pcb = NS(nets={n.net_id: n for n in NETS.values()}, footprints={'U1': NS(pads=array)},
         zones=[NS(net_name='POURED', layer='In2.Cu', teardrop=False)],
         board_info=NS(copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu'],
                       board_bounds=(0.0, 0.0, 100.0, 60.0)),
         pads_by_net={n.net_id: list(n.pads) for n in NETS.values()})

# ---- 1, 2. the rail and where it goes
got = rp._auto_rails(pcb, ['GND', 'VA', 'VB', 'VC', 'VD'], ['In1.Cu', 'In3.Cu', 'In3.Cu', 'In4.Cu', 'In4.Cu'])
check([(n, l) for n, l, _w in got] == [('RAIL', 'In4.Cu')],
      f"1. six balls, no pour, not named: a rail, on the shared layer with no other pad under its balls -- "
      f"{[(n, l) for n, l, _w in got]}")
check(got and '4' in got[0][2] and 'In3.Cu' in got[0][2],
      f"1. ...and the line says what stood under them on the other layer -- {got[0][2] if got else None}")
names = {n for n, _l, _w in got}
check(not names & {'FEW', 'GND', 'POURED', 'VA'},
      "2. five balls, a ground, a poured net and a named net are no rails")

# ---- 3. no layer several supplies share
got = rp._auto_rails(pcb, ['GND', 'VA', 'VC'], ['In1.Cu', 'In3.Cu', 'In4.Cu'])
check(got == [], f"3. every layer one net's: no rail added -- {got}")
got = rp._auto_rails(pcb, ['GND', 'VA', 'VC'], ['In3.Cu', 'In3.Cu', 'In4.Cu'])
check(got == [], f"3. a layer shared with a ground is no supply layer to add to -- {got}")

# ---- 4. the small pads
big = add('VB', 60.0, 10.0, size=2.0)
pcb.pads_by_net[net('VB').net_id].append(big)
small = rp._small_pads(pcb, [net('VB').net_id, net('GND').net_id])
check(net('GND').net_id not in small, "4. a ground has no small pads to leave out")
check((41.5, 33.4) in small[net('VB').net_id] and (60.0, 10.0) not in small[net('VB').net_id],
      "4. a net's pads under the size bar are listed by place, a large pad is not")

# ---- 5-8. the islands
ZC, EDGE, MT = 0.2, 0.5, 0.2
ZONE = [(1.0, 1.0), (99.0, 1.0), (99.0, 59.0), (1.0, 59.0)]
DOM = 1
DOM_PADS = [(float(x), float(y)) for x in range(5, 100, 10) for y in (5, 15, 25, 35, 45, 55)]
GEOM = {'copper': [], 'holes': [], 'board': box(0, 0, 100, 60), 'zc': ZC, 'edge': EDGE}
LOADS = [(20.0 + dx, 30.0 + dy) for dx, dy in ((0, 0), (1.5, 0), (0, 1.5), (-1.5, 0), (0, -1.5))]
PAIR = [(70.0, 30.0), (71.0, 30.0)]
SPINE = [(21.5, 30.0), (70.0, 30.0)]


def split(anchors, routes, small=None):
    seeds = {DOM: list(DOM_PADS), 2: list(anchors)}
    for path in routes:
        seeds[2] += rp.sample_route_for_voronoi(path, sample_interval=0.25)
    raw = voronoi_cells(seeds, (0, 0, 100, 60))
    out = rp._reach_and_sheet(DOM, raw, {DOM: list(DOM_PADS), 2: list(anchors)}, [(2, p) for p in routes], ZONE, MT,
                              {DOM: 'BG', 2: 'N2'}, GEOM, small=small)
    return [Polygon(p) for p in out.get(2, [])]


def holds(polys, x, y):
    return any(p.contains(Point(x, y)) for p in polys)


polys = split(LOADS + PAIR, [SPINE])
check(holds(polys, 70.5, 30.0) and holds(polys, 45.0, 30.0),
      "5. without the option the far pair has its island and the corridor to it")
polys = split(LOADS + PAIR, [SPINE], small={2: set(PAIR)})
check(not holds(polys, 70.5, 30.0) and not holds(polys, 45.0, 30.0),
      "6. with it, a far pair of small pads gets no island and no corridor")
check(all(holds(polys, x, y) for x, y in LOADS), "6. ...and the loads keep their island")
polys = split(LOADS + PAIR, [SPINE], small={2: set()})
check(holds(polys, 70.5, 30.0) and holds(polys, 45.0, 30.0),
      "7. with it, a far pair of LARGE pads keeps island and corridor")
polys = split(PAIR, [], small={2: set(PAIR)})
check(holds(polys, 70.5, 30.0), "8. a net whose only cluster is such a pair keeps that island")

# ---- 9. a packing trial adds no rails of its own
check('auto_rails' in plane_packing.PACK_OWN_ARGS and 'islands_at_loads' not in plane_packing.PACK_OWN_ARGS,
      "9. a packing trial takes the islands rule on and adds no rail of its own")

# ---- 10. end to end
board = os.path.join(ROOT, 'kicad_files', 'rp2350_fpga_eensy_prePlane.kicad_pcb')
with tempfile.TemporaryDirectory() as d:
    out = os.path.join(d, 'split.kicad_pcb')
    p = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_planes.py'), board, out,
                        '--nets', 'GND', '+3V3', '+1V1', '--plane-layers', 'In1.Cu', 'In2.Cu', 'In2.Cu',
                        '--auto-rails', '--islands-at-loads'], capture_output=True, text=True, cwd=d)
    txt = open(out, encoding='utf-8').read() if os.path.isfile(out) else ''
    check(p.returncode == 0 and 'Spine split:' in p.stdout and txt.count('(layer "In2.Cu")') >= 2,
          f"10. route_planes.py with both options pours the shared layer (exit {p.returncode})")
    if p.returncode != 0:
        print(p.stdout[-1500:] + p.stderr[-1500:])

print(f'{n_ok}/{n_all} checks passed')
sys.exit(0 if n_ok == n_all else 1)
