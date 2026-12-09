#!/usr/bin/env python3
"""The plane builders stamp a filled copper graphic's interior from its
column runs, and the maps are the ones the cell form built.

`build_via_obstacle_map` and `build_routing_obstacle_map` asked for every
foreign filled graphic's interior as cells and sorted them into runs at
every build. They now take the runs `filled_graphic_interior_runs` makes
straight from the shape's raster, which also keeps a board-level shape's
runs between builds -- a plane repair builds its whole-board via maps again
after every tap it takes back.

Checks, on an in-repo board with a footprint's filled copper (pads inside
it) plus a board-level filled shape on a net (concave, with a second one on
another layer):
  1. for every shape the runs are, row for row, the runs the cells sort
     into -- on the first call and on the next (the kept ones);
  2. the via map equals one built from the cell form, for a foreign net and
     for the shape's own net (whose shape is not stamped);
  3. so does the routing-layer map, on each layer;
  4. the interiors are in the maps (a cell deep inside the board-level shape
     blocks a via for a foreign net and not for its own).

    python3 tests/test_via_map_interior_runs.py
"""
import contextlib
import copy
import io
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

import plane_obstacle_builder as pob  # noqa: E402
from check_drc import (filled_graphic_shapes, filled_graphic_lift_nets,  # noqa: E402
                       graphic_own_pad_nets)
from kicad_parser import parse_kicad_pcb  # noqa: E402
from obstacle_map import (filled_graphic_interior_cells,  # noqa: E402
                          filled_graphic_interior_runs,
                          filled_graphic_interior_spans)
from routing_config import GridCoord, GridRouteConfig  # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb')
fails = []


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


assert os.path.getsize(BOARD) > 0
with contextlib.redirect_stdout(io.StringIO()):
    pcb = parse_kicad_pcb(BOARD)
art = next(s for s in pcb.segments if getattr(s, 'graphic_ring', None))
bb = pcb.board_info.board_bounds
net_a, net_b = sorted(n for n in pcb.nets if n)[:2]
cx, cy = (bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2


def board_shape(ring, layer, net):
    """One stroke of a board-level filled shape (no owning footprint)."""
    s = copy.copy(art)
    s.graphic_ring, s.owner_ref, s.net_id, s.layer = tuple(ring), '', net, layer
    (s.start_x, s.start_y), (s.end_x, s.end_y) = ring[0], ring[1]
    pcb.segments.append(s)


concave = [(cx - 3, cy - 2), (cx + 3, cy - 2), (cx + 3, cy + 2), (cx + 1, cy + 2),
           (cx + 1, cy), (cx - 3, cy)]
board_shape(concave, 'F.Cu', net_a)
board_shape([(cx - 2.5, cy + 2.5), (cx + 0.5, cy + 2.5), (cx - 1, cy + 4.2)], 'B.Cu', net_b)
shapes = filled_graphic_shapes(pcb)
clip = pcb.board_info.board_bounds

same, n_rows = True, 0
for grid in (0.1, 0.05):
    coord = GridCoord(grid)
    for sh in shapes:
        ref = filled_graphic_interior_spans(*filled_graphic_interior_cells(pcb, coord, sh, clip))
        for _ in range(2):
            got = filled_graphic_interior_runs(pcb, coord, sh, clip)
            same = same and got.dtype == ref.dtype and np.array_equal(got, ref)
        n_rows += len(ref)
ok(f'1: runs equal the sorted cells for {len(shapes)} shapes at two grids, twice',
   same and len(shapes) == 3 and n_rows > 100, f'{n_rows} rows')


def cell_form(pcb_data, coord, exclude_net_id):
    """The interiors as the builders took them before: cells, sorted into
    runs at the call."""
    shapes_ = filled_graphic_shapes(pcb_data)
    fps = getattr(pcb_data, 'footprints', None) or {}
    own = graphic_own_pad_nets(pcb_data) if any(s.owner_ref for s in shapes_) else {}
    out = []
    for sh in shapes_:
        if sh.net_id and sh.net_id == exclude_net_id:
            continue
        if own and exclude_net_id in filled_graphic_lift_nets(sh, own, fps):
            continue
        gx, gy = filled_graphic_interior_cells(pcb_data, coord, sh, clip)
        if len(gx):
            out.append((sh.layer, filled_graphic_interior_spans(gx, gy)))
    return out


cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'])
foreign = max(pcb.nets)


def both(build):
    got = build()
    real = pob._foreign_filled_graphic_interiors
    pob._foreign_filled_graphic_interiors = cell_form
    try:
        ref = build()
    finally:
        pob._foreign_filled_graphic_interiors = real
    return got, ref


via_same = True
for net in (foreign, net_a, net_b):
    got, ref = both(lambda: pob.build_via_obstacle_map(pcb, cfg, net, verbose=False))
    via_same = via_same and got.content_digest() == ref.content_digest()
ok('2: the via map is the one the cell form built (foreign net, each shape\'s own net)',
   via_same)

route_same = True
for layer in cfg.layers:
    for net in (foreign, net_a):
        got, ref = both(lambda: pob.build_routing_obstacle_map(
            pcb, cfg, net, layer, verbose=False))
        route_same = route_same and got.content_digest() == ref.content_digest()
ok('3: so is the routing-layer map, on each layer', route_same)

m_f = pob.build_via_obstacle_map(pcb, cfg, foreign, verbose=False)
no_art = copy.copy(pcb)
no_art.segments = [s for s in pcb.segments
                   if getattr(s, 'graphic_ring', None) != tuple(concave)]
m_none = pob.build_via_obstacle_map(no_art, cfg, foreign, verbose=False)
m_own = pob.build_via_obstacle_map(pcb, cfg, net_a, verbose=False)
sh_a = next(sh for sh in shapes if sh.ring == tuple(concave))
runs = filled_graphic_interior_runs(pcb, GridCoord(cfg.grid_step), sh_a, clip)
cells = [(int(gx), int(gy)) for gx, lo, hi in runs for gy in range(lo, hi + 1)]
only_art = [c for c in cells if not m_none.is_via_blocked(*c)]
ok('4: interior cells nothing else blocks block a foreign net\'s via, and not '
   'its own net\'s',
   len(only_art) > 20 and all(m_f.is_via_blocked(*c) for c in cells)
   and not any(m_own.is_via_blocked(*c) for c in only_art[:5]),
   f'{len(only_art)} of {len(cells)} cells')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
