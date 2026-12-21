#!/usr/bin/env python3
"""Every via a ball array's lattice places keeps the board's hole-to-hole rule from every other via, as it keeps the
copper clearance (awx/lattice_array.py: via_pitch, Array.via_near).

  python3 tests/test_622_lattice_via_hole_spacing.py

The ball lattice held two vias apart by a via and the clearance alone, over the eight steps round a point. A via in a
ball's pad stands on the diagonal of the via sites beside the ball, half a pitch each way off: at a 0.8 mm pitch
0.57 mm from them, where a 0.45 mm via and a 0.09 mm clearance ask 0.54 -- but where the board's 0.5 mm hole-to-hole
between two 0.2 mm holes asks 0.7. The field shipped some two hundred such pairs; every bus's grade took the lanes
they held off the board and the group went down the fab ladder rung after rung. The row-part lattice and the fan's
depth already read the rule (QfnArray.vv, fan_depth); the ball lattice now reads it the same way, through one
function, over every step nearer than it, not the eight alone.

On an 8 x 8 ball array:
  1. at 0.8 mm, a 0.45 / 0.2 mm via, 0.09 mm clearance, 0.5 mm hole-to-hole: the four diagonal steps are too near,
     with the four along the rows and columns, and nothing farther;
  2. ...a hole-to-hole rule that asks less than the copper (0.2 mm): the four along the rows and columns alone, as
     before;
  3. at 0.5 mm with the same rules: every step nearer than 0.7 mm, two steps along a row among them -- not the eight
     round the point alone;
  4. in every case, a step is too near exactly when its length is under via_pitch;
  5. the row-part lattice, the fan's depth and the ends at row parts read the same via_pitch, and an end at a row
     part keeps the rule from the board's own holes (its vias', its drilled pads');
  6. the witness: the copper alone (the rule as it was) leaves the diagonals of case 1 free, so check 1 can fail.
"""
import contextlib
import inspect
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from kicad_parser import parse_kicad_pcb                      # noqa: E402
import lattice_array as RE                                    # noqa: E402
import lattice_group as LG                                    # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N = 8
fails = []


def check(ok, what, got=None):
    print(('PASS: ' if ok else 'FAIL: ') + what + ('' if ok or got is None else f' -- got {got}'))
    if not ok:
        fails.append(what)


def rules(h2h):
    return {'fan_track': 0.1, 'track': 0.1, 'clearance': 0.09, 'via_size': 0.45, 'via_drill': 0.2, 'grid': 0.025,
            'pair_gap': 0.1, 'hole_to_hole': h2h}


def board(pitch):
    """an N x N ball array at `pitch`, each ball on a net of its own with a test point beside the array"""
    nets = [f'D{k}' for k in range(N * N)]
    num = {nm: i + 1 for i, nm in enumerate(nets)}
    d = 0.6 * pitch
    balls = '\n'.join(f'    (pad "{chr(65 + j)}{i + 1}" smd circle (at {i * pitch:.3f} {j * pitch:.3f}) (size {d:.3f} {d:.3f}) '
                      f'(layers "F.Cu" "F.Mask" "F.Paste") (net {num[nets[j * N + i]]} "{nets[j * N + i]}"))'
                      for j in range(N) for i in range(N))
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {12 + (k % N) * 1.5} {(k // N) * 1.5})
    (property "Reference" "TP{k}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num[nm]} "{nm}"))
  )''' for k, nm in enumerate(nets))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{chr(10).join(f'  (net {i} "{nm}")' for nm, i in num.items())}
  (footprint "t:BGA" (layer "F.Cu") (at 0 0)
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
{tps}
  (gr_rect (start -5 -5) (end 25 15) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def array(td, pitch, h2h):
    path = os.path.join(td, f'b{pitch}_{h2h}.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board(pitch))
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
        if 'U1' not in pcb.footprints or len(pcb.footprints['U1'].pads) != N * N:
            raise SystemExit('BROKEN TEST: U1 is not the ball array this test is about')
        R = RE.Array(pcb, 'U1', LAYERS, rules(h2h), (14.0, 3.0))
    if abs(R.hx - pitch / 2) > 1e-6 or abs(R.hy - pitch / 2) > 1e-6:
        raise SystemExit(f'BROKEN TEST: the lattice\'s half pitch is not {pitch / 2} ({R.hx}, {R.hy})')
    return R


def steps(R, near):
    """the steps of `near` in half pitches (the lattice's own unit, m points each)"""
    return {(a_ // R.m, c_ // R.m) for a_, c_ in near}


def exact(R, near, vv):
    """every step within a wide window is in `near` exactly when it is shorter than vv"""
    got = steps(R, near)
    K = int(math.ceil(vv / min(R.hx, R.hy))) + 3
    bad = [(a_, c_) for a_ in range(-K, K + 1) for c_ in range(-K, K + 1) if (a_, c_) != (0, 0)
           and ((math.hypot(a_ * R.hx, c_ * R.hy) < vv - 1e-6) != ((a_, c_) in got))]
    return not bad, bad[:6]


def main():
    orth = {(1, 0), (-1, 0), (0, 1), (0, -1)}
    diag = {(1, 1), (1, -1), (-1, 1), (-1, -1)}
    with tempfile.TemporaryDirectory() as td:
        r = rules(0.5)
        vv = RE.via_pitch(r['via_size'], r['clearance'], r)
        check(abs(vv - 0.7) < 1e-9, 'LIVENESS: 0.5 mm between two 0.2 mm holes asks 0.7 mm between the centres', vv)
        R1 = array(td, 0.8, 0.5)
        n1 = steps(R1, R1.via_near(r['via_size'], r['clearance']))
        check(n1 == orth | diag, '1. 0.8 mm pitch, 0.5 mm hole-to-hole: the eight steps round a point, the diagonals '
              'among them, and nothing farther', sorted(n1))
        r2 = rules(0.2)
        R2 = array(td, 0.8, 0.2)
        n2 = steps(R2, R2.via_near(r2['via_size'], r2['clearance']))
        check(n2 == orth, '2. a hole-to-hole rule asking less than the copper: the four along rows and columns alone, '
              'as before', sorted(n2))
        R3 = array(td, 0.5, 0.5)
        n3 = steps(R3, R3.via_near(r['via_size'], r['clearance']))
        check((2, 0) in n3 and (0, 2) in n3 and (2, 1) in n3, '3. 0.5 mm pitch: two steps along a row are too near '
              '(0.5 < 0.7) -- not the eight round the point alone', sorted(n3))
        for what, R, rr in (('case 1', R1, r), ('case 2', R2, r2), ('case 3', R3, r)):
            ok, bad = exact(R, R.via_near(rr['via_size'], rr['clearance']), RE.via_pitch(rr['via_size'], rr['clearance'], rr))
            check(ok, f'4. {what}: a step is too near exactly when it is shorter than via_pitch', bad)
        src_q = inspect.getsource(RE.QfnArray.__init__)
        src_f = inspect.getsource(RE.fan_depth)
        src_g = inspect.getsource(LG._solve)
        berth_ = src_g[src_g.index('def choose_berths'):src_g.index('def place_clash(')]
        check('via_pitch(' in src_q and 'via_pitch(' in src_f and 'RE.via_pitch(' in berth_,
              '5. the row-part lattice, the fan\'s depth and the ends at row parts read the same via_pitch')
        check("rules.get('hole_to_hole'" in berth_ and 'Bp.vias' in berth_,
              '5. an end at a row part keeps the board\'s hole-to-hole from the board\'s own vias and drilled pads')
        old = {(a_, c_) for a_ in (-1, 0, 1) for c_ in (-1, 0, 1) if (a_, c_) != (0, 0)
               and math.hypot(a_ * R1.hx, c_ * R1.hy) < r['via_size'] + r['clearance'] - 1e-6}
        check(not (old & diag), '6. WITNESS: by the copper alone the diagonals of case 1 are free, so check 1 can fail',
              sorted(old))
    print(f'\n{"FAILED: " + str(len(fails)) if fails else "all passed"}')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
