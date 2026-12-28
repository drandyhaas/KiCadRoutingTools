#!/usr/bin/env python3
"""Tests for bga_fanout handling of non-orthogonally-placed BGAs (issue #137).

Builds a small synthetic ball grid placed at 45° and checks that:
  - analyze_bga_grid FAILS on it in the global frame (the original bug), and
  - the rotate-into-local-frame transform recovers a correct axis-aligned grid,
  - the forward/back transforms round-trip;
  - bga_fanout.py takes such an array: its guard against staggered packages
    (#500) asked for their rows on the board, where a turned array's stand in
    one another's gaps, and refused every one of them.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))  # #522
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_tools'))  # #522

from kicad_parser import Pad, Footprint, PCBData, BoardInfo, local_to_global
from bga_fanout.grid import analyze_bga_grid
from bga_fanout.rotate_frame import (is_orthogonal, to_axis_aligned_frame,
                                     back_transform_results)


def _make_bga(ref, cx, cy, rotation, n=5, pitch=0.8):
    """n x n ball grid, footprint placed at `rotation` about (cx, cy)."""
    fp = Footprint(reference=ref, footprint_name="BGA-TEST", x=cx, y=cy,
                   rotation=rotation, layer="F.Cu", value="")
    pads = []
    half = (n - 1) / 2.0
    k = 1
    for r in range(n):
        for c in range(n):
            lx = (c - half) * pitch
            ly = (r - half) * pitch
            gx, gy = local_to_global(cx, cy, rotation, lx, ly)
            pads.append(Pad(
                component_ref=ref, pad_number=f"{k}", global_x=gx, global_y=gy,
                local_x=lx, local_y=ly, size_x=0.4, size_y=0.4, shape="circle",
                layers=["F.Cu"], net_id=k, net_name=f"n{k}", rotation=0.0))
            k += 1
    fp.pads = pads
    bi = BoardInfo(layers={}, copper_layers=["F.Cu", "B.Cu"], board_bounds=None)
    pbn = {}
    for p in pads:
        pbn.setdefault(p.net_id, []).append(p)
    pcb = PCBData(board_info=bi, nets={}, footprints={ref: fp}, vias=[],
                  segments=[], pads_by_net=pbn)
    return pcb


def _turned_board(path, angle, n=6, pitch=0.8):
    """A board of an n x n ball array turned by ANGLE and one pad a net along the board's edge"""
    half = (n - 1) / 2.0
    ball = ''.join(f'(pad "{k}" smd circle (at {(k % n - half) * pitch:g} {(k // n - half) * pitch:g} {angle}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {k + 1} "n{k}"))'
                   for k in range(n * n))
    row = ''.join(f'(pad "{k}" smd rect (at {k * 1.0:g} 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net {k + 1} "n{k}"))' for k in range(n * n))
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n'
                '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
                '(setup (pad_to_mask_clearance 0)) (net 0 "")' + ''.join(f'(net {k + 1} "n{k}")' for k in range(n * n)) + '\n'
                f'(footprint "t:BGA" (layer "F.Cu") (at 120 120 {angle}) (property "Reference" "U1" (at 0 0) (layer "F.SilkS")) {ball})\n'
                f'(footprint "t:ROW" (layer "F.Cu") (at 102 102) (property "Reference" "J1" (at 0 0) (layer "F.SilkS")) {row})\n'
                '(gr_rect (start 100 100) (end 140 140) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))\n')


def _fan_out(angle):
    """(exit code, what bga_fanout.py says of itself, its log) on such a board"""
    tool = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router', 'bga_fanout.py')
    with tempfile.TemporaryDirectory(prefix='turned_') as td:
        src, dst = os.path.join(td, 'b.kicad_pcb'), os.path.join(td, 'o.kicad_pcb')
        _turned_board(src, angle)
        r = subprocess.run([sys.executable, '-X', 'utf8', tool, src, '--output', dst, '--component', 'U1', '--nets', '*', '--track-width', '0.1',
                            '--clearance', '0.1', '--via-size', '0.45', '--via-drill', '0.2'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        if 'Traceback' in r.stderr:
            raise AssertionError('BROKEN TEST: bga_fanout.py\n' + r.stderr[-1500:])
        said = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
        return r.returncode, json.loads(said.group(1)) if said and os.path.exists(dst) else {}, r.stdout


def _ok(name, cond):
    print(f"  {'PASS' if cond else 'FAIL'}  {name}")
    return cond


def main():
    results = []

    # 0/90/180/270 are orthogonal; 45/-45/30 are not.
    results.append(_ok("is_orthogonal classifies angles",
                       is_orthogonal(0) and is_orthogonal(90) and is_orthogonal(-90)
                       and not is_orthogonal(45) and not is_orthogonal(-45)
                       and not is_orthogonal(30)))

    # A 5x5 BGA at 45° is NOT recognised in the global frame (the bug).
    pcb45 = _make_bga("U1", 100.0, 100.0, 45.0, n=5)
    g_global = analyze_bga_grid(pcb45.footprints["U1"])
    bad = g_global is None or len(g_global.rows) != 5 or len(g_global.cols) != 5
    results.append(_ok("global-frame grid analysis fails on 45° BGA", bad))

    # After rotating into the footprint frame, the grid is recovered (5x5).
    rp, back = to_axis_aligned_frame(pcb45, "U1")
    g_local = analyze_bga_grid(rp.footprints["U1"])
    good = (g_local is not None and len(g_local.rows) == 5 and len(g_local.cols) == 5
            and abs(g_local.pitch_x - 0.8) < 0.01 and abs(g_local.pitch_y - 0.8) < 0.01)
    results.append(_ok("transformed grid recovers 5x5 / pitch 0.8", good))

    # The transformed footprint is axis-aligned (rotation 0).
    results.append(_ok("transformed footprint rotation == 0",
                       rp.footprints["U1"].rotation == 0.0))

    # Forward (real->rotated) then back (rotated->real) round-trips a point.
    fp = pcb45.footprints["U1"]
    px, py = fp.pads[7].global_x, fp.pads[7].global_y      # real position
    rpx, rpy = rp.footprints["U1"].pads[7].global_x, rp.footprints["U1"].pads[7].global_y
    bx, by = back(rpx, rpy)
    results.append(_ok("back(transform(p)) == p",
                       abs(bx - px) < 1e-6 and abs(by - py) < 1e-6))

    # back_transform_results maps track/via dicts in place.
    tracks = [{"start": (rpx, rpy), "end": (rpx + 1.0, rpy)}]
    vias = [{"x": rpx, "y": rpy}]
    back_transform_results(tracks, vias, [], back)
    results.append(_ok("back_transform_results maps a track start to the real ball",
                       abs(tracks[0]["start"][0] - px) < 1e-6
                       and abs(tracks[0]["start"][1] - py) < 1e-6
                       and abs(vias[0]["x"] - px) < 1e-6))

    # Issue #283: a ±90° (orthogonal, so no frame transform) BGA whose rotation
    # transform left ~1e-6mm FP noise in the global coordinates must still
    # resolve the true grid - the noise used to split each real row/column into
    # near-duplicates and the dominant-pitch histogram reported 0.00mm, which
    # then divided-by-zero in the underpad escape (zynq_ad9364 U1).
    pcb90 = _make_bga("U1", 100.0, 100.0, -90.0, n=5)
    for i, p in enumerate(pcb90.footprints["U1"].pads):
        p.global_x += ((i * 37) % 3 - 1) * 8e-7
        p.global_y += ((i * 53) % 3 - 1) * 8e-7
    g_noise = analyze_bga_grid(pcb90.footprints["U1"])
    good = (g_noise is not None
            and len(g_noise.rows) == 5 and len(g_noise.cols) == 5
            and abs(g_noise.pitch_x - 0.8) < 0.01
            and abs(g_noise.pitch_y - 0.8) < 0.01)
    results.append(_ok("FP-noise -90° BGA resolves true 5x5 / pitch 0.8 (issue #283)",
                       good))

    # The command line, end to end: as many balls out of an array at 135 and
    # at 45 degrees as out of the same one at 0.
    straight = _fan_out(0)
    results.append(_ok(f"bga_fanout.py: every ball asked for gets out at 0 degrees ({straight[1].get('escaped')})",
                       straight[0] == 0 and straight[1].get('escaped', 0) == straight[1].get('requested', -1) > 0))
    for angle in (45, 135):
        code, said, log = _fan_out(angle)
        results.append(_ok(f"bga_fanout.py: and as many at {angle} degrees (exit {code}, {said.get('escaped')})",
                           code == 0 and said.get('escaped') == straight[1].get('escaped') and 'is not a grid array' not in log))

    passed = sum(results)
    print(f"\n{passed}/{len(results)} bga rotation tests passed")
    print("=" * 60)
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
