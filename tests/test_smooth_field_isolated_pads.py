"""The #958 fine-pitch field box leaves out a footprint's ISOLATED pads.

`smooth_octolinear_chains` refuses an equal-length rewrite (#958 phase 2) inside
a fine-pitch pad field, because there the space a staircase leaves open is an
escape corridor. The field's box used to be `get_footprint_bounds` over ALL the
footprint's pads. A SO-DIMM socket's contacts are fine pitch, but its two latch
pads sit ~19 mm from them, so the box covered the whole area under the module:
open board where the module's signals run. A monotone one-cell staircase has
the same length as its clean elbow, so the tie is the only way the smoother can
remove it, and every such staircase there was kept as routed (topside board,
/FAULT_N: a 70-leg staircase 12 mm from the nearest contact).

`fine_pitch_field_bounds` drops pads whose nearest pad is more than 4x the
footprint's median nearest-neighbour spacing away (and more than 1 mm). The box
is never larger than before and is identical whenever no pad is isolated: a QFP,
a BGA, a QFN with its exposed pad and thermal vias. So #958's own case
(ft2232h_jtag U4, tests/test_958_tie_keeps_fine_pitch_field.py) is guarded
exactly as before.
"""
import math
import os
import sys

REPO = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'py_tools'))

from kicad_parser import (Pad, Net, PCBData, BoardInfo, Segment, Footprint,
                          get_footprint_bounds)
import pcb_modification
from pcb_modification import (smooth_octolinear_chains, fine_pitch_field_bounds,
                              pad_field_is_corridor)

fails = []
W = 0.2
CLR = 0.2


def check(name, cond, detail=""):
    print(("  PASS " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def _pad(ref, num, x, y, sx, sy, net_id=0, net_name=''):
    return Pad(component_ref=ref, pad_number=str(num), global_x=x, global_y=y,
               local_x=0.0, local_y=0.0, size_x=sx, size_y=sy, shape='rect',
               layers=['F.Cu'], net_id=net_id, net_name=net_name, drill=0)


def _fp(ref, pads):
    return Footprint(reference=ref, footprint_name='synthetic', x=0.0, y=0.0,
                     rotation=0.0, layer='F.Cu', pads=pads)


def sodimm(ref='J1', x0=20.0, y0=10.0, n=40):
    """Two contact rows 0.6 mm pitch, staggered 0.3 mm (0.3 mm axis pitch),
    rows 0.8 mm apart, plus two 2 x 2 mm latch pads 19 mm below."""
    pads = []
    for k in range(n):
        pads.append(_pad(ref, 2 * k + 1, x0 + 0.6 * k, y0, 0.35, 1.0, 2, '/OTHER'))
        pads.append(_pad(ref, 2 * k + 2, x0 + 0.3 + 0.6 * k, y0 + 0.8, 0.35, 1.0, 2, '/OTHER'))
    pads.append(_pad(ref, 'L1', x0 - 2.0, y0 + 19.0, 2.0, 2.0))
    pads.append(_pad(ref, 'L2', x0 + 0.6 * n + 2.0, y0 + 19.0, 2.0, 2.0))
    return _fp(ref, pads)


def lqfp64_u4():
    """ft2232h_jtag's U4 (LQFP-64 10x10 P0.5) at its measured centre."""
    cx, cy, pads = 124.5, 107.0, []
    for k in range(16):
        o = -3.75 + 0.5 * k
        pads += [_pad('U4', 4 * k + 1, cx - 5.7, cy + o, 1.5, 0.3),
                 _pad('U4', 4 * k + 2, cx + 5.7, cy + o, 1.5, 0.3),
                 _pad('U4', 4 * k + 3, cx + o, cy - 5.7, 0.3, 1.5),
                 _pad('U4', 4 * k + 4, cx + o, cy + 5.7, 0.3, 1.5)]
    return _fp('U4', pads)


def bga(n=10, p=0.8):
    return _fp('U1', [_pad('U1', i * n + j, i * p, j * p, 0.4, 0.4)
                      for i in range(n) for j in range(n)])


def qfn16_ep_vias():
    """QFN-16 3x3 P0.5 with a 1.7 mm exposed pad carrying 9 thermal-via pads."""
    pads = []
    for k in range(4):
        o = -0.75 + 0.5 * k
        pads += [_pad('U2', 4 * k + 1, -1.45, o, 0.8, 0.25),
                 _pad('U2', 4 * k + 2, 1.45, o, 0.8, 0.25),
                 _pad('U2', 4 * k + 3, o, -1.45, 0.25, 0.8),
                 _pad('U2', 4 * k + 4, o, 1.45, 0.25, 0.8)]
    pads.append(_pad('U2', 'EP', 0.0, 0.0, 1.7, 1.7))
    for i in (-0.5, 0.0, 0.5):
        for j in (-0.5, 0.0, 0.5):
            pads.append(_pad('U2', 'EP', i, j, 0.3, 0.3))
    return _fp('U2', pads)


def t_isolated_latch_pads_leave_the_box():
    fp = sodimm()
    check('sodimm is a corridor field', pad_field_is_corridor(fp, W, CLR))
    old = get_footprint_bounds(fp, margin=0.0)
    new = fine_pitch_field_bounds(fp)
    check('old box spans the latch pads', old[3] > 29.0, f'{old}')
    check('new box ends at the contact rows', new[3] < 11.5, f'{new}')
    check('new box keeps both contact rows', new[1] <= 9.5 and new[3] >= 11.3, f'{new}')
    check('new box is inside the old', new[0] >= old[0] and new[1] >= old[1]
          and new[2] <= old[2] and new[3] <= old[3], f'{old} -> {new}')


def t_no_isolated_pad_keeps_the_old_box():
    for name, fp in (('LQFP-64 (U4)', lqfp64_u4()), ('BGA 10x10 0.8', bga()),
                     ('QFN-16 + EP + thermal vias', qfn16_ep_vias())):
        old = get_footprint_bounds(fp, margin=0.0)
        new = fine_pitch_field_bounds(fp)
        check(f'{name}: box unchanged', all(abs(a - b) < 1e-9 for a, b in zip(old, new)),
              f'{old} -> {new}')


def t_the_958_case_is_still_in_the_field():
    bad = [(129.000, 103.500), (128.100, 102.600), (125.500, 102.600)]
    bx0, by0, bx1, by1 = fine_pitch_field_bounds(lqfp64_u4())
    inside = any(min(a[0], b[0]) <= bx1 and max(a[0], b[0]) >= bx0
                 and min(a[1], b[1]) <= by1 and max(a[1], b[1]) >= by0
                 for a, b in zip(bad, bad[1:]))
    check('ft2232h U4: the losing 2-leg variant still lies in the field', inside,
          f'box {bx0:.2f},{by0:.2f}..{bx1:.2f},{by1:.2f}')


# A one-cell staircase on the 0.05 grid, 12 mm below the contacts and 7 mm above
# the latch pads: D V D V ... from (30, 22) heading down-right.
def _staircase(x=30.0, y=22.0, steps=20, g=0.05):
    pts = [(x, y)]
    for _ in range(steps):
        x, y = x + g, y + g
        pts.append((round(x, 4), round(y, 4)))
        y += g
        pts.append((round(x, 4), round(y, 4)))
    return pts


def _smooth_under_socket():
    fp = sodimm()
    pts = _staircase()
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                    width=W, layer='F.Cu', net_id=1) for a, b in zip(pts, pts[1:])]
    ends = [_pad('R1', 1, pts[0][0], pts[0][1], 0.05, 0.05, 1, '/SIG'),  # tiny: no pad-entry anchors
            _pad('R2', 1, pts[-1][0], pts[-1][1], 0.05, 0.05, 1, '/SIG')]
    pcb = PCBData(footprints={'J1': fp},
                  nets={1: Net(1, '/SIG'), 2: Net(2, '/OTHER')},
                  segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                       board_bounds=(0.0, 0.0, 100.0, 100.0)),
                  pads_by_net={1: ends, 2: [q for q in fp.pads if q.net_id == 2]})
    n_in = len(pcb.segments)
    smooth_octolinear_chains([], pcb, clearance=CLR)
    return n_in, len(pcb.segments)


def t_a_staircase_under_the_module_is_straightened():
    n_in, n_out = _smooth_under_socket()
    check('staircase 12 mm off the contacts collapses', n_out <= n_in // 4, f'{n_in} -> {n_out} segs')


def t_the_old_box_kept_it():
    # The test bites: with the all-pads box the same staircase is refused.
    saved = pcb_modification.fine_pitch_field_bounds
    pcb_modification.fine_pitch_field_bounds = lambda fp, **k: get_footprint_bounds(fp, margin=0.0)
    try:
        n_in, n_out = _smooth_under_socket()
    finally:
        pcb_modification.fine_pitch_field_bounds = saved
    check('with the all-pads box it stays a staircase', n_out > 2, f'{n_in} -> {n_out} segs')


if __name__ == '__main__':
    t_isolated_latch_pads_leave_the_box()
    t_no_isolated_pad_keeps_the_old_box()
    t_the_958_case_is_still_in_the_field()
    t_a_staircase_under_the_module_is_straightened()
    t_the_old_box_kept_it()
    if fails:
        print(f"\nFAILED: {len(fails)}: {fails}")
        sys.exit(1)
    print("\nALL PASS")
