#!/usr/bin/env python3
"""A ball array's lattice stands on the layer its pads stand on, whatever its first pad is (awx/lattice_array.py:
Array.pad_layer).

  python3 tests/test_622_lattice_pad_layer.py

The lattice read the layer off the array's FIRST pad, and fell back to the board's first copper layer when that pad
named none of them. A paste-only aperture (a pad on the paste layer alone) or a through-hole peg (whose copper is every
layer, `*.Cu`) names none, so a part on the back whose first pad was one of those was read as standing on the front:
its points and cuts were read on the wrong layer. On a 4-layer board, a 4 x 4 ball array at 0.8 mm:

1. on the back, its first pad a paste-only aperture: the lattice stands on the back;
2. on the back, its first pad a through-hole peg: the lattice stands on the back;
3. the same two on the front: the lattice stands on the front;
4. on the back, every pad a ball (the first one names the back): on the back, as it always was;
5. the witness: read off the first pad alone, cases 1 and 2 stand on the front, so checks 1-2 can fail.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from kicad_parser import parse_kicad_pcb                      # noqa: E402
import lattice_array as RE                                    # noqa: E402

RULES = {'fan_track': 0.1, 'track': 0.1, 'clearance': 0.1, 'via_size': 0.3, 'via_drill': 0.15, 'grid': 0.025,
         'pair_gap': 0.1, 'hole_to_hole': 0.25}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH = 4, 0.8
fails = []


def check(ok, what, got=None):
    print(('PASS: ' if ok else 'FAIL: ') + what + ('' if ok or got is None else f' -- got {got}'))
    if not ok:
        fails.append(what)


def board(side, first):
    """a 4 x 4 ball array on `side` ('F' or 'B'), its first pad `first`: 'paste', 'peg' or None; a test point per
    ball, east of it"""
    nets = [f'D{k}' for k in range(N * N)]
    num = {nm: i + 1 for i, nm in enumerate(nets)}
    lead = ''
    if first == 'paste':
        lead = f'    (pad "" smd rect (at 0 0) (size 0.3 0.3) (layers "{side}.Paste"))\n'
    elif first == 'peg':
        lead = '    (pad "" thru_hole circle (at -1.6 -1.6) (size 1.0 1.0) (drill 0.6) (layers "*.Cu" "*.Mask"))\n'
    balls = '\n'.join(f'    (pad "{chr(65 + j)}{i + 1}" smd circle (at {i * PITCH:.3f} {j * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "{side}.Cu" "{side}.Mask" "{side}.Paste") (net {num[nets[j * N + i]]} "{nets[j * N + i]}"))'
                      for j in range(N) for i in range(N))
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {10 + (k % N) * 1.5} {(k // N) * 1.5})
    (property "Reference" "TP{k}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num[nm]} "{nm}"))
  )''' for k, nm in enumerate(nets))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{chr(10).join(f'  (net {i} "{nm}")' for nm, i in num.items())}
  (footprint "t:BGA" (layer "{side}.Cu") (at 0 0)
    (property "Reference" "U1" (at 0 -2) (layer "{side}.SilkS"))
{lead}{balls}
  )
{tps}
  (gr_rect (start -5 -5) (end 20 10) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def read(td, side, first):
    path = os.path.join(td, f'{side}_{first}.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board(side, first))
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    fp = pcb.footprints.get('U1')
    want = N * N + (1 if first else 0)
    if fp is None or len(fp.pads) != want:
        raise SystemExit(f'BROKEN TEST: U1 is not the {want}-pad array this test is about')
    lead = fp.pads[0]
    if first and (lead.pad_number != '' or any(l_ in LAYERS for l_ in lead.layers)):
        raise SystemExit(f'BROKEN TEST: U1\'s first pad names a copper layer ({lead.layers}); the case needs one that '
                         f'names none')
    with contextlib.redirect_stdout(io.StringIO()):
        R = RE.Array(pcb, 'U1', LAYERS, RULES, (12.0, 2.0))
    return R, fp


def main():
    with tempfile.TemporaryDirectory() as td:
        for side, first, want, what in (
                ('B', 'paste', 'B.Cu', '1. on the back, first pad a paste-only aperture'),
                ('B', 'peg', 'B.Cu', '2. on the back, first pad a through-hole peg'),
                ('F', 'paste', 'F.Cu', '3. on the front, first pad a paste-only aperture'),
                ('F', 'peg', 'F.Cu', '3. on the front, first pad a through-hole peg'),
                ('B', None, 'B.Cu', '4. on the back, every pad a ball')):
            R, fp = read(td, side, first)
            check(R.pad_layer == want, f'{what}: the lattice stands on {want}', R.pad_layer)
            if first and side == 'B':
                before = next((l_ for l_ in fp.pads[0].layers if l_ in LAYERS), LAYERS[0])
                check(before == 'F.Cu', f'5. witness ({first}): read off the first pad alone it stands on the front',
                      before)
    if fails:
        print(f'\n{len(fails)} FAILED')
        sys.exit(1)
    print('\nALL PASS')


if __name__ == '__main__':
    main()
