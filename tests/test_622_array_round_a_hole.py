#!/usr/bin/env python3
"""An array of balls that stands round a hole in the board has no way across it.

The lattice of a ball array is where the bus step's lanes and vias stand beside its balls. It read the board's edges
for a part with rows of pins alone, not for an array: a module of 662 balls stands round three holes routed in its
carrier, up to 32 mm long, and its lanes were drawn straight across them on every layer. And how far copper keeps
off an edge was asked for by a name nobody set, 0.3 mm on every board.

Twelve by twelve balls at 1 mm without the six by six in the middle, a hole of 4.6 mm in the board there:

  1. no lattice point stands in the hole or nearer its edge than a track's half and what the board asks for, on any
     layer, and no via site nearer than a via's half and that
  2. farther off the lattice is as it is with no hole
  3. the board asks what its project says (min_copper_edge_clearance), the clearance where that is more, and what
     the run was told goes before both
  4. the witness: with the edges not read, points and via sites stand in the hole
  5. where every point of the lattice stands far enough off the board's edge for a track but the outermost not for a via, no via site is there: a pin of a
     connector had its via 0.1 mm nearer the edge than its board allows, and the whole step was thrown away for it
  6. a small part's pad on the far side of the hole gets no track straight across it, nor through an area of the
     board that keeps tracks off, on the layers that says; a pad that itself stands nearer an edge than the board
     asks still has its ways off, none nearer than it stands

    python3 tests/test_622_array_round_a_hole.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), TESTS_DIR]

import shapely                                                                 # noqa: E402

import lattice_array                                                           # noqa: E402
import pad_agents                                                              # noqa: E402
import test_622_array_with_no_lattice as made                                  # noqa: E402
from kicad_parser import parse_kicad_pcb                                       # noqa: E402

RULES = dict(fan_track=0.1, track=0.1, clearance=0.1, via_size=0.3, via_drill=0.15, grid=0.025, pair_gap=0.1)
AT, HALF = (30.0, 20.0), 2.3                 # the array's middle, and half the hole's side
HOLE = shapely.box(AT[0] - HALF, AT[1] - HALF, AT[0] + HALF, AT[1] + HALF)


def board(folder, name, hole, asks):
    """the array on a board with the HOLE or without, whose project asks for so many mm between copper and an edge"""
    balls = [(f'{"ABCDEFGHJKLM"[r]}{c + 1}', c - 5.5, r - 5.5, 0.5, 0.5, 'circle', f'N{r}_{c}') for r in range(12) for c in range(12) if not (3 <= r < 9 and 3 <= c < 9)]
    path = os.path.join(folder, name + '.kicad_pcb')
    made.board(path, [('U1', *AT, 0, balls)])
    with open(path, encoding='utf-8') as f:
        text = f.read()
    if hole:
        ring = list(HOLE.exterior.coords)
        text = text[:text.rstrip().rfind(')')] + ''.join(
            f'\t(gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))\n' for a, b in zip(ring, ring[1:])) + ')\n'
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-4] + '_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_copper_edge_clearance': asks}}}}, f)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    if len(pcb.board_info.board_cutouts or ()) != hole:
        raise SystemExit(f'BROKEN TEST: {pcb.board_info.board_cutouts} is not the hole this board was made with')
    return pcb


def lattice(pcb, rules=RULES, edges=True):
    reads = lattice_array.Array._edges
    if not edges:
        lattice_array.Array._edges = lambda *_a: None
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return lattice_array.Array(pcb, 'U1', list(pcb.board_info.copper_layers), rules, (55.0, 20.0))
    finally:
        lattice_array.Array._edges = reads


def main():
    check = made.check
    with tempfile.TemporaryDirectory() as folder:
        whole_pcb = board(folder, 'whole', False, 0.4)
        whole = lattice(whole_pcb)
        far = {q: HOLE.distance(shapely.Point(whole.X[q[0]], whole.Y[q[1]])) for q in set().union(whole.site_ok, *whole.free.values())}
        for k, (what, asks, rules, edge) in enumerate((('a board that asks for 0.4 mm', 0.4, RULES, 0.4), ('one that asks for less than the clearance', 0.05, RULES, 0.1),
                                                       ('a run that was told 0.25 mm', 0.4, {**RULES, 'edge': 0.25}, 0.25))):
            pcb = board(folder, f'hole{k}', True, asks)
            A, r_t, r_v = lattice(pcb, rules), rules['fan_track'] / 2 + edge - 1e-6, rules['via_size'] / 2 + edge - 1e-6
            near = [q for its in A.free.values() for q in its if far[q] < r_t], [q for q in A.site_ok if far[q] < r_v]
            check(f'{what}: no point within {r_t:.3f} mm of the hole, no via site within {r_v:.3f}', not near[0] and not near[1], near)
            check('...and farther off the lattice of a board without the hole',
                  all(A.free[l_] == {q for q in its if far[q] >= r_t} for l_, its in whole.free.items()) and A.site_ok == {q for q in whole.site_ok if far[q] >= r_v},
                  {l_: len(its ^ A.free[l_]) for l_, its in whole.free.items()})
        # ---- a row of via sites at the board's edge
        from check_drc import board_edge_geometry
        ring = shapely.MultiLineString([[*r, r[0]] for r in board_edge_geometry(whole_pcb.board_info, rect_ring=True)[0]])
        off = {q: ring.distance(shapely.Point(whole.X[q[0]], whole.Y[q[1]])) for q in far}
        rim = min(off.values())
        A = lattice(whole_pcb, {**RULES, 'edge': rim - 0.1})           # (a track's half 0.05, a via's 0.15)
        gone = whole.site_ok - A.site_ok
        check('the outermost via sites nearer the board\'s edge than a via may stand are none, every point there as before', A.free == whole.free and gone and gone == {q for q in whole.site_ok if off[q] < rim + 0.05 - 1e-6},
              (len(gone), rim, {l_: len(its ^ A.free[l_]) for l_, its in whole.free.items()}))
        # ---- a small part's track (pad_agents._Copper): the tracks that hang its pad on a lane
        pcb, box = board(folder, 'links', True, 0.4), (AT[0] - 8, AT[1] - 8, AT[0] + 8, AT[1] + 8)
        pcb.board_info.keepouts = [*(pcb.board_info.keepouts or []), dict(polygon=[(AT[0] - 1, AT[1] - 9), (AT[0] + 1, AT[1] - 9), (AT[0] + 1, AT[1] - 7), (AT[0] - 1, AT[1] - 7)],
                                                                         holes=[], layers={'In1.Cu'}, tracks_allowed=False, vias_allowed=True)]
        cu, west, east = pad_agents._Copper(pcb, RULES, box), AT[0] - HALF - 0.5, AT[0] + HALF + 0.5
        goes = lambda a, b, layer='In1.Cu': bool(cu.ways(a, [b], 0, layer)[1].any())                                                            # noqa: E731
        got = goes((west, AT[1]), (east, AT[1])), goes((west, AT[1]), (west, AT[1] + 2)), goes((west, AT[1] - 5), (east, AT[1] - 5))
        check('no track across the hole, one beside it and one past it', got == (False, True, True), got)
        got = goes((west, AT[1] - 8), (east, AT[1] - 8)), goes((west, AT[1] - 8), (east, AT[1] - 8), 'In2.Cu'), goes((west, AT[1] - 6.9), (east, AT[1] - 6.9)), goes((west, AT[1] - 6.8), (east, AT[1] - 6.8))
        check('none through an area on the layer it keeps tracks off nor within the clearance of it, one on another layer', got == (False, True, False, True), got)
        near_ = AT[0] - HALF - 0.2                      # (0.2 mm off the hole, where 0.45 is asked for a track's middle)
        got = goes((near_, AT[1]), (near_ - 1, AT[1])), goes((near_, AT[1]), (near_ - 1, AT[1] + 2)), goes((near_, AT[1]), (near_ + 0.1, AT[1])), cu.clear((near_, AT[1]), (near_ - 1, AT[1]), 0, 'In1.Cu')
        check('a pad nearer the hole than that has its way off, none nearer; what is no pad has none', got == (True, True, False, False), got)
        blind = lattice(pcb, edges=False)
        inside = sum(far[q] == 0 for its in blind.free.values() for q in its), sum(far[q] == 0 for q in blind.site_ok)
        check('with the edges not read points and via sites stand in the hole', min(inside) > 20, inside)
    print('an array round a hole: ' + (f'FAIL ({len(made.FAILS)})' if made.FAILS else 'PASS'))
    return 1 if made.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
