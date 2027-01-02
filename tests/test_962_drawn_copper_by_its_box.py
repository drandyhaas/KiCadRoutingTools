"""A part's drawn copper is measured against the outline only where its boxes
do not decide it.

The seat gate asks at every place of a walk whether the copper a footprint
draws (an antenna, a tab) stays on the board. The exact measure samples every
shape against every edge: on a part that has no legal pose the walk spent over
a minute on it, after every anneal. The box of each shape, taken once for each
turn, now answers where it is past the outline's extent or meets no edge
(`seeder._graphic_copper_bounds`), and the answers are the exact measure's.
"""
import contextlib
import io
import os
import random
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_placer'))
import _path  # noqa: E402,F401
import check_drc  # noqa: E402
import pose_score  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from placement import seeder  # noqa: E402

BOARD, PART = os.path.join(ROOT, 'kicad_files', 'watchy.kicad_pcb'), 'AE1'
POSES = 250


def main():
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(BOARD)
        st = pose_score.make_state(pcb, BOARD)
    exact, asked = check_drc.graphic_outline_overrun, [0]

    def counted(*a, **k):
        asked[0] += 1
        return exact(*a, **k)
    fp, bi = pcb.footprints[PART], pcb.board_info
    shapes = seeder._graphic_copper_shapes(st, PART)
    x0, y0, x1, y1 = bi.board_bounds
    rng, wrong, past = random.Random(3), [], 0
    check_drc.graphic_outline_overrun = counted
    try:
        for _ in range(POSES):
            x, y, rot = rng.uniform(x0 - 2, x1 + 2), rng.uniform(y0 - 2, y1 + 2), 90.0 * rng.randrange(4)
            st.parts[PART].ensure_rotation(rot)
            at = SimpleNamespace(parsed_pose=fp.parsed_pose, x=x, y=y, rotation=rot, layer=fp.layer)
            true = max(0.0, max(exact(check_drc._reposed_shape(s, at) or s, bi)[0] for s in shapes))
            got = seeder.graphic_copper_past(st, PART, x, y, rot, 1e-6)
            whole = seeder.graphic_copper_past(st, PART, x, y, rot)
            past += true > 1e-6
            if (got > 1e-6) != (true > 1e-6) or got > true + 2e-6 or abs(whole - true) > 1e-9:
                wrong.append((x, y, rot, got, whole, true))
    finally:
        check_drc.graphic_outline_overrun = exact
    ok = not wrong and 20 < past < POSES - 20 and asked[0] < POSES * len(shapes)
    print(f"{'PASS' if ok else 'FAIL'}: {POSES} poses, {past} past the outline, {len(wrong)} answers differ "
          f"{wrong[:2]}; {asked[0]} of {2 * POSES * len(shapes)} shapes measured")
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
