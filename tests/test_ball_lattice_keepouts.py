#!/usr/bin/env python3
"""The ball array's lattice keeps the board's keep-out areas off its points and via sites (lattice_array.Array).

  python3 tests/test_ball_lattice_keepouts.py

The lattice is where the bus step's lanes and vias at a ball array stand. It read the board's keep-out areas (the
rule areas and the mask artwork, mask_artwork.routing_keepouts) only for a row part (QfnArray), so a lane or a via
the bus step laid at a BGA could stand inside a rule area that keeps tracks and vias off. On a 4-layer board's
0.8 mm ball array (an 11 x 11 BGA), with a rule area over its north-east corner on the board's second copper layer
(an inner one, read off the board) that keeps tracks and vias off:

The lattice as the class ships (Array.reads_keepouts as it stands):

1. no lattice point on that layer stands within a track's half and the clearance of the area;
2. no via site stands within a via's half and the clearance of it, on any layer (a via spans them all), and those
   sites are the array's ko_sites;
3. the points on the other layers are as they were (the area keeps that layer alone);
4. the witness: with the areas not read (Array.reads_keepouts False) the same lattice has points and via sites
   inside that reach, so checks 1-2 can fail.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from kicad_parser import parse_kicad_pcb                      # noqa: E402
import lattice_array as RE                                    # noqa: E402
from run_utils import evidence                               # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb')
REF = 'U30'
AREA = [(84.0, 90.5), (88.6, 90.5), (88.6, 95.0), (84.0, 95.0)]     # (over the array's north-east corner)
RULES = {'fan_track': 0.1, 'track': 0.1, 'clearance': 0.1, 'via_size': 0.3, 'via_drill': 0.15, 'grid': 0.025,
         'pair_gap': 0.1}
fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def with_area(src, dst, layer):
    zone = (f'  (zone (net 0) (net_name "") (layers "{layer}") (uuid "00000000-0000-4000-8000-0000000ba11a") '
            '(name "corner")\n'
            '    (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25) (filled_areas_thickness no)\n'
            '    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) '
            '(footprints allowed))\n'
            '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            '    (polygon (pts ' + ' '.join(f'(xy {x:.4f} {y:.4f})' for x, y in AREA) + ')))\n')
    with open(src, encoding='utf-8') as fh:
        text = fh.read()
    with open(dst, 'w', encoding='utf-8') as fh:
        fh.write(text[:text.rstrip().rfind(')')] + zone + ')\n')


def lattice(pcb, reads=None):
    """the array's lattice as the class ships (READS None), or with its keep-out reading set to READS"""
    was = RE.Array.reads_keepouts
    if reads is not None:
        RE.Array.reads_keepouts = reads
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return RE.Array(pcb, REF, list(pcb.board_info.copper_layers), RULES, (150.0, 95.0))
    finally:
        RE.Array.reads_keepouts = was


def main():
    import shapely
    evidence(BOARD, 'fixture board')
    td = tempfile.mkdtemp()
    try:
        board = os.path.join(td, 'area.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            layers = list(parse_kicad_pcb(BOARD).board_info.copper_layers)
        if len(layers) < 3:
            raise SystemExit(f'BROKEN TEST: {BOARD} has no inner copper layer ({layers})')
        inner = layers[1]
        with_area(BOARD, board, inner)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            pcb = parse_kicad_pcb(board)
        if not any(k_.get('name') == 'corner' for k_ in pcb.board_info.keepouts):
            raise SystemExit('BROKEN TEST: the rule area is not read as a keep-out')
        if REF not in pcb.footprints or len(pcb.footprints[REF].pads) != 121:
            raise SystemExit(f'BROKEN TEST: {REF} is not the 121-ball array this test is about')
        area = shapely.Polygon(AREA)
        r_t = RULES['fan_track'] / 2 + RULES['clearance']
        r_v = RULES['via_size'] / 2 + RULES['clearance']

        def near(A, q, r):
            return area.distance(shapely.Point(A.X[q[0]], A.Y[q[1]])) < r - 1e-6

        def census(A):
            return ([q for q in A.free[inner] if near(A, q, r_t)], [q for q in A.site_ok if near(A, q, r_v)],
                    {l_: len(A.free[l_]) for l_ in A.free if l_ != inner})
        off, on = lattice(pcb, False), lattice(pcb)
        (t0, v0, o0), (t1, v1, o1) = census(off), census(on)
        check(not t1, f'1: no point on the area\'s layer within a track\'s reach of it ({len(t1)} left)')
        check(not v1 and on.ko_sites and all(near(on, q, r_v) for q in on.ko_sites),
              f'2: no via site within a via\'s reach of it ({len(v1)} left), {len(on.ko_sites)} taken as ko_sites')
        check(o1 == o0, f'3: the other layers\' points as they were ({o1} vs {o0})')
        check(t0 and v0, f'4: the witness -- not read, {len(t0)} point(s) and {len(v0)} via site(s) stand in reach')
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print('ball lattice keep-outs: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
