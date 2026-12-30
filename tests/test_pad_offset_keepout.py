#!/usr/bin/env python3
"""Pad via/track keepout must be measured from the REAL pad center, not the
quantized grid cell, so a track centerline cannot sit a sub-cell closer to a
pad than the clearance on the side the pad's center rounds toward (issue #70:
residual sub-cell PAD-SEGMENT violations at fine grid).

At a margin of nothing the cells asked are those at the pad's corners, up to the
buffer off them (the board edge's exemption asks so): the ones a cell by cell
reading finds, and of a pad as large as a board without a table of the whole of it.

    python3 tests/test_pad_offset_keepout.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))  # #522
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_tools'))  # #522

from routing_utils import pad_blocked_cells_array, iter_pad_blocked_cells


def run():
    fails = []
    total = 0

    def check(name, cond):
        nonlocal total
        total += 1
        if not cond:
            fails.append(name)

    grid = 0.05
    # A pad whose real center is 0.016mm above the grid (like kit U203.13 at
    # y=77.216 -> cell 77.20). Rect half_height 0.30, margin 0.30 (track 0.2 +
    # clearance 0.2 -> 0.1+0.2=0.30). The cell 12 rows up (0.60mm from the cell
    # center) is at real distance 0.60 - 0.016 = 0.584mm from the real center;
    # its rect distance is 0.584 - 0.30 = 0.284 < 0.30 margin -> must block.
    # Measured from the quantized cell it is exactly 0.30 -> escapes the strict
    # '<' test (the 0.016mm overlap bug).
    pad_gx, pad_gy = 0, 0
    half_w, half_h = 0.975, 0.30
    margin = 0.30
    off_y = 0.016  # real center above the grid cell

    def blocked(off):
        cells = pad_blocked_cells_array(pad_gx, pad_gy, half_w, half_h, margin,
                                        grid, corner_radius=0.0, off_x=0.0, off_y=off)
        return {(int(x), int(y)) for x, y in cells}

    target = (0, 12)  # 12 rows up = 0.60mm at 0.05 grid

    # With no offset (legacy), the cell at exactly margin is NOT blocked.
    check("legacy (off=0) leaves the exactly-at-margin cell unblocked",
          target not in blocked(0.0))
    # With the real sub-cell offset, the cell is now within margin -> blocked.
    check("offset blocks the sub-cell-inside cell", target in blocked(off_y))
    # A cell one row further out stays free (no gross over-block).
    check("cell beyond margin stays free", (0, 13) not in blocked(off_y))

    # iter_pad_blocked_cells (plane generator) must agree with the array twin.
    # NOTE the ordering is load-bearing: `blocked()` above has already run, so
    # pad_blocked_cells_array's memo (_PAD_OFFSETS_CACHE) is WARM for exactly
    # this geometry key. The generator must not be served from that cache --
    # see the "DELIBERATELY NOT MEMOIZED" note in routing_utils. A memo
    # fast-path pasted into the generator returns instead of yielding, so it
    # emits zero cells and every pad silently loses its keep-out (02f5375a,
    # shipped in v0.20.4).
    def gen_cells(off):
        return {(gx, gy) for gx, gy in
                iter_pad_blocked_cells(pad_gx, pad_gy, half_w, half_h, margin,
                                       grid, corner_radius=0.0, off_y=off)}

    gen = gen_cells(off_y)
    check("generator blocks the sub-cell-inside cell too", target in gen)
    check("generator matches array twin", gen == blocked(off_y))
    # Explicit non-emptiness, so a generator that yields nothing fails with a
    # message that names the cause instead of only tripping the set compare.
    check("generator yields cells on a WARM array-twin cache", len(gen) > 0)
    # And it must stay independent of call order: cold-cache first, then warm.
    for key_off, name in ((0.021, "cold"), (0.021, "warm-after-array")):
        if name == "warm-after-array":
            pad_blocked_cells_array(pad_gx, pad_gy, half_w, half_h, margin,
                                    grid, corner_radius=0.0, off_y=key_off)
        got = gen_cells(key_off)
        check(f"generator is call-order independent ({name})", len(got) > 0)

    def corners(hw, hh, step, dx, dy):
        """the cells within half a step of a corner of the pad, a cell at a time"""
        out = set()
        for ex in range(-int(hw / step) - 3, int(hw / step) + 4):
            for ey in range(-int(hh / step) - 3, int(hh / step) + 4):
                x, y = abs(ex * step - dx), abs(ey * step - dy)
                if x > hw - step / 2 and y > hh - step / 2 and max(x - hw, 0.0) ** 2 + max(y - hh, 0.0) ** 2 < (step / 2) ** 2:
                    out.add((40 + ex, -7 + ey))
        return out
    for hw, hh, dx, dy in ((0.31, 0.92, 0.012, -0.021), (0.4, 0.25, 0.0, 0.0), (1.02, 0.11, 0.019, 0.004)):
        got = pad_blocked_cells_array(40, -7, hw, hh, 0.0, grid, corner_buffer=grid / 2, off_x=dx, off_y=dy)
        want = corners(hw, hh, grid, dx, dy)
        check(f"a margin of nothing: the cells at the corners of a {2 * hw} x {2 * hh} pad", want and set(map(tuple, got.tolist())) == want)
    import tracemalloc
    tracemalloc.start()
    got = pad_blocked_cells_array(40, -7, 88.74, 15.145, 0.0, 0.025, corner_buffer=0.0125, off_x=0.004, off_y=-0.011)
    most = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    check(f"...of one 177 mm wide with no table of all of it ({most >> 20} MB)", 0 < len(got) < 40 and most < 8 << 20)

    print("=" * 60)
    if fails:
        for f in fails:
            print(f"  FAIL  {f}")
        print(f"\n{len(fails)} failure(s)")
        return 1
    print("  PASS  pad keepout measured from the real center: blocks the")
    print("        sub-cell-inside cell (array + generator agree), no over-block")
    print(f"\n{total}/{total} checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(run())
