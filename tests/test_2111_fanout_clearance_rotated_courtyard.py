#!/usr/bin/env python3
"""#2111: the fanout-clearance cap pass holds courtyards apart on the
courtyards themselves when a part stands off the quarter-turn lattice.

The pass's hard courtyard gate measured the axis-aligned box AROUND each
rotated courtyard. For a part at 135 degrees that box is wider than the part,
so a neighbour standing clear of the courtyard already overlapped its box in
the input; the gate read that box overlap as pre-existing and let a move take
the two real courtyards from apart to overlapping -- a `courtyards_overlap`
error in KiCad's DRC on a run that printed "0 unresolved".

The fixture is the in-repo BGA crop with one cap turned to 135 degrees and
set 0.6 mm to the right, written by the placement writer into a temp folder.

  1. The input discriminates: the cap pair's boxes overlap while its
     courtyards are apart. If that stops holding the test is BROKEN, not
     passed.
  2. After the pass, no same-side courtyard pair that was apart on the input
     intersects (fails before the fix, naming the pair).
  3. Control: the same fixture without the edit -- every part on the
     lattice -- gives exactly the placements it gave before the fix.

No kicad-cli: it runs in the suite image.
"""
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _d in ('', 'py_router', 'py_placer', 'py_tools', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from run_utils import evidence  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from placement.fanout_clearance import repair_fanout_clearance  # noqa: E402
from placement.legality import (footprint_side, place_local_shape,  # noqa: E402
                                rect_gap, rotate_local_bounds, shape_overlap)
from placement.parser import (extract_courtyard_bboxes,  # noqa: E402
                              extract_courtyard_shapes)
from placement.writer import write_placed_output  # noqa: E402

FIXTURE = os.path.join(HERE, 'fixtures', '1067', 'u30_crop.kicad_pcb')
TURNED, NEIGHBOUR = 'C14', 'C79'
TURN_POSE = (97.0, 94.4, 135.0)
CLEAR = 0.1

#: The placements the pass gave on the unedited fixture before #2111, every
#: part there on the lattice: (ref, x, y, rot), rounded to the micron.
CONTROL = sorted([
    ('C14', 96.6, 94.6, 180.0), ('C18', 102.2, 95.4, 0.0),
    ('C24', 99.4, 100.8, 270.0), ('C25', 100.2, 97.6, 0.0),
    ('C33', 99.6, 96.4, 180.0), ('C62', 104.021, 100.577, 90.0),
    ('C63', 104.2, 94.8, 0.0), ('C79', 99.2, 94.6, 180.0),
])


def _copy_fixture(dst_dir, name):
    dst = os.path.join(dst_dir, name + '.kicad_pcb')
    shutil.copyfile(FIXTURE, dst)
    shutil.copyfile(os.path.splitext(FIXTURE)[0] + '.kicad_pro',
                    os.path.splitext(dst)[0] + '.kicad_pro')
    return dst


def _boxes_and_courts(path, poses=None):
    """{ref: (side, box, courtyard)} at the file's poses, or `poses` where
    given ({ref: (x, y, rot)})."""
    pcb = parse_kicad_pcb(path)
    bbs = extract_courtyard_bboxes(path)
    shapes = extract_courtyard_shapes(path)
    out = {}
    for ref, fp in pcb.footprints.items():
        side = footprint_side(fp)
        local = (shapes.get(ref) or {}).get(side)
        if local is None or ref not in bbs:
            continue
        x, y, rot = (poses or {}).get(ref, (fp.x, fp.y, fp.rotation))
        b = rotate_local_bounds(*bbs[ref], rot)
        out[ref] = (side, (x + b[0], y + b[1], x + b[2], y + b[3]),
                    place_local_shape(local[0], x, y, rot))
    return out


def _intersecting(parts):
    refs = sorted(parts)
    rows = {}
    for i, a in enumerate(refs):
        for b in refs[i + 1:]:
            if parts[a][0] != parts[b][0]:
                continue
            area = shape_overlap(parts[a][2], parts[b][2])[0]
            if area > 0.0:
                rows[(a, b)] = area
    return rows


def _run(path):
    result = repair_fanout_clearance(parse_kicad_pcb(path), path,
                                     clearance=CLEAR, netclass_ceiling=CLEAR)
    return {p['reference']: (p['new_x'], p['new_y'], p['new_rotation'])
            for p in result['placements']}, result


def main():
    failures = []
    with tempfile.TemporaryDirectory() as td:
        # --- the variant: one cap turned off the lattice ---------------------
        base = _copy_fixture(td, 'base')
        var = os.path.join(td, 'var.kicad_pcb')
        x, y, rot = TURN_POSE
        write_placed_output(base, var, [{'reference': TURNED, 'new_x': x,
                                         'new_y': y, 'new_rotation': rot}])
        shutil.copyfile(os.path.splitext(base)[0] + '.kicad_pro',
                        os.path.splitext(var)[0] + '.kicad_pro')
        evidence(var, 'the turned-cap variant')

        before = _boxes_and_courts(var)
        a, b = before[TURNED], before[NEIGHBOUR]
        gap = rect_gap(a[1], b[1])
        dist = a[2].distance(b[2])
        if not (gap < 0.0 and dist > 0.0):
            print(f'BROKEN TEST: the input no longer discriminates -- '
                  f'{TURNED}/{NEIGHBOUR} box gap {gap:+.3f} mm, courtyard '
                  f'distance {dist:.3f} mm (want a negative box gap and '
                  f'apart courtyards)')
            return 2
        print(f'input: {TURNED}/{NEIGHBOUR} box gap {gap:+.3f} mm, '
              f'courtyards {dist:.3f} mm apart')

        poses, result = _run(var)
        after = _boxes_and_courts(var, poses)
        was = _intersecting(before)
        now = _intersecting(after)
        new = {k: v for k, v in now.items() if k not in was}
        if new:
            failures.append('courtyards apart on the input intersect after '
                            'the pass: ' + ', '.join(
                                f'{p[0]}/{p[1]} {v:.3f} mm2'
                                for p, v in sorted(new.items())))
        else:
            print(f'variant: {len(poses)} moved, no new courtyard '
                  f'intersection (unresolved {result["unresolved"]})')

        # --- control: every part on the lattice, placements unchanged --------
        ctl = _copy_fixture(td, 'ctl')
        evidence(ctl, 'the unedited fixture')
        cposes, _r = _run(ctl)
        got = sorted((r, round(p[0], 3), round(p[1], 3), round(p[2], 3))
                     for r, p in cposes.items())
        if got != CONTROL:
            failures.append(f'control placements changed: {got}')
        else:
            print(f'control: {len(got)} placements unchanged')

    for f in failures:
        print('FAIL:', f)
    if failures:
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
