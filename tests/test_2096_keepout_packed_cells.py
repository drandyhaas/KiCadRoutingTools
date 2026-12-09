#!/usr/bin/env python3
"""#2096: the production keep-out path packs (gx, gy) cells into int64 keys and
unions them with np.union1d, instead of building Python tuple sets, sorting
them in Python and copying them back into an int32 array.

`ref_cells` reproduces the OLD pipeline exactly, from the same cached raster
outputs `_rasterize_polygon_box` / `_box_masked_cells`: the set(zip(...)) interior,
the set(zip(...)) clearance band, `sorted()` of the tuples and the int32 array.
Every check below compares the new packed path against that reference, including
row ORDER (np.array_equal), for convex / concave / negative-coordinate / overlapping
zones, extra == 0 and extra > 0, and an empty (degenerate) raster. It also stamps
a real board grid with one and several layers, and verifies that the public
`_polygon_grid_cells` still returns a set of (gx, gy) tuples for the out-of-scope
callers in tests/test_keepout.py and tests/test_net_keepouts.py.

    python3 tests/test_2096_keepout_packed_cells.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import numpy as np                                            # noqa: E402

import obstacle_map as om                                     # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from routing_config import GridRouteConfig, GridCoord         # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
FAILED = []
COORD_LIMIT = 1 << 23          # the packing constants assume |gx|, |gy| < 2^23


def check(ok, what):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}")
    if not ok:
        FAILED.append(what)


def ref_cells(zones, coord, extra=0.0):
    """The exact (gx, gy) int32 array the pre-#2096 code emitted.

    Interior: `_polygon_grid_cells`' set(zip(...)) of the masked raster cells.
    Band: the same set(zip(...)) over `edge_dist < extra - GRID_TIE_EPS` from
    the raster with `margin=extra + grid_step`. Final: np.array(sorted(...)).
    """
    all_cells = set()
    for zone in zones:
        gx_lo, gy_lo, nx, _ny, inside, _ = om._rasterize_polygon_box(
            zone, coord, margin=0.0)
        if inside is not None:
            gx_sel, gy_sel = om._box_masked_cells(gx_lo, gy_lo, nx, inside)
            all_cells |= set(zip(gx_sel.tolist(), gy_sel.tolist()))
    if extra > 0:
        for zone in zones:
            gx_lo, gy_lo, nx, _ny, inside, edge_dist = om._rasterize_polygon_box(
                zone, coord, extra + coord.grid_step)
            if inside is not None:
                band_x, band_y = om._box_masked_cells(
                    gx_lo, gy_lo, nx, edge_dist < extra - om.GRID_TIE_EPS)
                all_cells |= set(zip(band_x.tolist(), band_y.tolist()))
    return np.array(sorted(all_cells), dtype=np.int32).reshape(-1, 2)


def packed_union(zones, coord):
    """The packed path's array for a zone list: union the per-zone key arrays."""
    keys = np.empty(0, dtype=np.int64)
    for zone in zones:
        keys = np.union1d(keys, om._polygon_grid_cells_packed(zone, coord))
    return om._unpack_keys(keys)


def within_limit(arr):
    return not len(arr) or bool((np.abs(arr.astype(np.int64)) < COORD_LIMIT).all())


def assert_parity(zones, coord, extra, label):
    want = ref_cells(zones, coord, extra)
    got = packed_union(zones, coord) if extra == 0 else _cells_via_stub(zones, coord, extra)
    check(np.array_equal(got, want), f"{label}: packed array == reference "
          f"(rows {got.shape[0]} vs {want.shape[0]}, order exact)")
    check(within_limit(want), f"{label}: all cells within +/-2^23")
    if len(want):
        check(got.dtype == np.int32 and got.ndim == 2 and got.shape[1] == 2,
              f"{label}: (K, 2) int32 array")


class _Zone:
    def __init__(self, points):
        self.points = points


class _PCB:
    def __init__(self, zones):
        self.keepout_zones = zones


class _RecordingObstacles:
    def __init__(self):
        self.cells = []
        self.vias = []

    def add_blocked_cells_batch(self, cells):
        self.cells.append(np.array(cells, copy=True))

    def add_blocked_vias_batch(self, vias):
        self.vias.append(np.array(vias, copy=True))


def _stamp(zones, coord, layers, extra):
    obstacles = _RecordingObstacles()
    pcb = _PCB([_Zone(z) for z in zones])
    cfg = GridRouteConfig(layers=layers, grid_step=float(coord.grid_step),
                          keepout_enabled=True)
    om.add_user_keepout_obstacles(obstacles, pcb, cfg, coord, len(layers), extra)
    return obstacles


def _cells_via_stub(zones, coord, extra):
    """Read back the (gx, gy) array the function stamps, via the recording stub."""
    rec = _stamp(zones, coord, ['F.Cu'], extra)
    return rec.vias[0] if rec.vias else np.empty(0, dtype=np.int32).reshape(-1, 2)


def board_zones():
    """Two overlapping keep-out polygons on the real board's grid."""
    bb = parse_kicad_pcb(BOARD).board_info.board_bounds
    cx, cy = (bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2
    a = [(cx - 12, cy - 8), (cx - 2, cy - 8), (cx - 2, cy + 4), (cx - 12, cy + 4)]
    b = [(cx - 7, cy - 2), (cx + 3, cy - 2), (cx + 3, cy + 8),
         (cx - 2, cy + 8), (cx - 7, cy + 3)]   # concave and overlapping a
    return [a, b]


def main():
    if not os.path.isfile(BOARD):
        print(f"BROKEN TEST: fixture {BOARD} missing")
        return 2
    coord = GridCoord(0.1)

    convex = [(10.0, 10.0), (16.0, 10.0), (16.0, 14.0), (10.0, 14.0)]
    concave = [(30.0, 10.0), (38.0, 10.0), (38.0, 18.0), (34.0, 18.0),
               (34.0, 13.0), (30.0, 13.0)]
    negative = [(-8.0, -6.0), (-3.0, -6.0), (-3.0, -2.0), (-8.0, -2.0)]
    degenerate = [(1.0, 1.0), (2.0, 2.0)]      # < 3 points -> inside is None
    overlap = [convex, [(13.0, 12.0), (19.0, 12.0), (19.0, 16.0), (13.0, 16.0)]]

    print("1. packed raster matches the reference pipeline (exact rows/order)")
    assert_parity([convex], coord, 0.0, "convex extra=0")
    assert_parity([concave], coord, 0.0, "concave extra=0")
    assert_parity([negative], coord, 0.0, "negative coords extra=0")
    assert_parity(overlap, coord, 0.0, "two overlapping zones extra=0")
    assert_parity([convex], coord, 0.3, "convex extra=0.3 (clearance band)")
    assert_parity([negative], coord, 0.3, "negative coords extra=0.3")
    assert_parity([degenerate], coord, 0.0, "empty raster extra=0")
    assert_parity([], coord, 0.3, "no zones extra=0.3")

    print("2. np.union1d removed exactly the duplicates the set removed")
    raw = sum(len(om._polygon_grid_cells_packed(z, coord)) for z in overlap)
    unioned = len(packed_union(overlap, coord))
    check(raw > unioned and unioned == len(ref_cells(overlap, coord, 0.0)),
          f"overlap dedup: {raw} raw keys -> {unioned} unique rows == reference")

    print("3. real board grid: stamped cell batches identical to reference")
    zones = board_zones()
    for layers in (['F.Cu'], ['F.Cu', 'In1.Cu', 'B.Cu']):
        for extra in (0.0, 0.25):
            want = ref_cells(zones, coord, extra)
            rec = _stamp(zones, coord, layers, extra)
            tag = f"{len(layers)} layer(s) extra={extra}"
            check(len(rec.cells) == len(layers), f"{tag}: one cell batch per layer")
            if want.size:
                for li, batch in enumerate(rec.cells):
                    expect = np.hstack([want, np.full((len(want), 1), li, dtype=np.int32)])
                    check(np.array_equal(batch, expect),
                          f"{tag}: layer {layers[li]} batch == reference")
                check(np.array_equal(rec.vias[0] if rec.vias else np.empty((0, 2)),
                                     want), f"{tag}: via batch == reference")
            else:
                check(not rec.cells and not rec.vias, f"{tag}: nothing stamped")

    print("4. the public helper keeps its set-of-tuples contract")
    cells = om._polygon_grid_cells(convex, coord)
    check(isinstance(cells, set) and all(isinstance(c, tuple) and len(c) == 2
                                         for c in cells),
          "_polygon_grid_cells returns a set of (gx, gy) tuples")
    check(cells == set(map(tuple, ref_cells([convex], coord, 0.0))),
          "and the set contents match the reference cells")

    print(f"\n{'FAILED: ' + str(len(FAILED)) if FAILED else 'ALL PASS'}")
    return 1 if FAILED else 0


if __name__ == '__main__':
    sys.exit(main())
