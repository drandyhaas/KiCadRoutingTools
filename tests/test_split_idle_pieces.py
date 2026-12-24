#!/usr/bin/env python3
"""route_planes.py, a layer several nets share: a piece of the split takes ground where it joins something.

  python3 tests/test_split_idle_pieces.py

A split gives each net the ground round its own pads and joins its groups by corridors. A group no corridor reaches keeps
a patch of its own, and a background pad inside another net's patch a pocket: with one pad on it such a piece joins
nothing -- the pad has its via or needs one either way -- and it takes ground from the pour it lies in, is a pour more for
KiCad to fill and for every step after it to model. On two boards with every layer poured, 32 of 81 pours and 39 of 156
held no two things of their net.

The board: 40 x 30 mm, four copper layers; GND and R on the front. A wall of W's pads down the middle no corridor passes.
R: four pads left of it, one alone right of it. GND: pads all round.

1. R has one pour, round its four pads; the one beyond the wall has none.
2. The step says how many it left out.
3. A net whose every piece holds one thing keeps its largest: a pour asked for is never none.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_patch_on_kept_ground import BAD, N, check, pours, writer       # noqa: E402


def main():
    from shapely.geometry import Point, Polygon
    smd = lambda ref, net, x, y: (ref, x, y, net, 'F.Cu', 0.6, 0.6)                          # noqa: E731
    wall = [(f'W{k}', 20.0, round(0.9 + 0.7 * k, 2), 'W', 'F.Cu', 0.6, 0.6) for k in range(42)]
    ground = [smd('G1', 'GND', 4, 24), smd('G2', 'GND', 14, 24), smd('G3', 'GND', 34, 24), smd('G4', 'GND', 34, 4),
              smd('G5', 'GND', 14, 4)]

    def split(td, name, rails):
        b, out = os.path.join(td, f'{name}.kicad_pcb'), os.path.join(td, f'{name}_out.kicad_pcb')
        writer()(b, wall + ground + rails, [], w=40, h=30)
        r = subprocess.run([sys.executable, tool('route_planes.py'), b, out, '--nets', 'GND', 'R', '--plane-layers', 'F.Cu', 'F.Cu',
                            '--clearance', '0.15'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check(f'{name}: the pour step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
        new = pours(evidence(out, 'the poured board'))
        return [Polygon(q) for n, _l, _o, _p, q in new if n == 'R'], \
            [ln.strip() for ln in r.stdout.splitlines() if 'left out' in ln]
    with tempfile.TemporaryDirectory(prefix='idle_pieces_') as td:
        mine, said = split(td, 'a group and one pad', [smd('R1', 'R', 5, 10), smd('R2', 'R', 9, 10), smd('R4', 'R', 5, 14),
                                                               smd('R5', 'R', 9, 14), smd('R3', 'R', 30, 14)])
        box = [[round(c, 1) for c in g.bounds] for g in mine]
        check('1. one pour of R, round its four pads', len(mine) == 1 and all(mine[0].contains(Point(x, y)) for x in (5, 9)
                                                                              for y in (10, 14)), f'{box}')
        check('2. the step says so', len(said) == 1 and said[0].startswith('1 piece(s)'), f'{said}')
        mine, _said = split(td, 'two single pads', [smd('R1', 'R', 6, 18), smd('R3', 'R', 30, 14)])
        check('3. of a net with one pad on each piece the largest stays', len(mine) == 1,
              f'{[[round(c, 1) for c in g.bounds] for g in mine]}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
