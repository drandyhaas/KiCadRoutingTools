#!/usr/bin/env python3
"""A trapezoid pad's `rect_delta` copper is copper (#2103).

KiCad's trapezoid pad -- `(pad "1" smd trapezoid (size w h) (rect_delta dx dy))`
-- moves each corner by half the delta: a 1.025 x 1.4 pad with delta 0.6 0 is
2.0 mm tall at one end and 0.8 mm at the other. The parser never read the
delta and modelled the pad as its `(size ...)` rectangle, so route.py laid
another net's track across the wide end, KiCad reported `shorting_items`, and
check_drc graded the board clean. The pad now carries its outline in
`Pad.polygons` and its box is grown to hold that copper.

Checks:
  A. the one-pad board's trapezoid parses as KiCad's outline (corners as
     pcbnew 10 builds them), its box grown by |dy| across and |dx| along, and
     a zero delta stays the plain rectangle with no outline
  B. trapezoid_pad_polygon at 90 degrees turns about the copper centre, and
     a dy delta widens the pad's +y side
  C. a paste opening: a positive margin is a grown box holding the outline,
     zero margin the outline
  D. check_drc refuses a foreign track 0.05 mm inside the wide end (outside
     the old size rectangle), and the obstacle map blocks that track's cells

    python3 tests/test_2103_trapezoid_pad_copper.py
"""
import contextlib
import io
import math
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import check as run_check, evidence, tool        # noqa: E402
from check_drc import point_to_pad_distance                      # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402

FAILS = []

PAD = '''		(pad "1" smd trapezoid
			(at 0 0)
			(size 1.025 1.4)
			(rect_delta 0.6 0)
			(layers "F.Cu" "F.Mask" "F.Paste")
			(net 1 "N1")
			(uuid "00000000-0000-4000-8000-000000000001")
		)
'''

TRACK = '''	(segment
		(start -1.5 -1.1)
		(end 2.0 -1.1)
		(width 0.3)
		(layer "F.Cu")
		(net 2)
		(uuid "00000000-0000-4000-8000-000000000009")
	)
'''

BOARD = '''(kicad_pcb
	(version 20241229)
	(generator "synth")
	(generator_version "9.0")
	(general (thickness 1.6) (legacy_teardrops no))
	(paper "A4")
	(layers
		(0 "F.Cu" signal)
		(2 "B.Cu" signal)
		(1 "F.Mask" user)
		(3 "B.Mask" user)
		(13 "F.Paste" user)
		(5 "F.SilkS" user "F.Silkscreen")
		(25 "Edge.Cuts" user)
	)
	(setup
		(pad_to_mask_clearance 0)
	)
	(net 0 "")
	(net 1 "N1")
	(net 2 "N2")
	(gr_rect
		(start -10.0 -6.0)
		(end 10.0 6.0)
		(stroke (width 0.1) (type default))
		(fill no)
		(layer "Edge.Cuts")
		(uuid "00000000-0000-4000-8000-000000000003")
	)
	(footprint "test:D1"
		(layer "F.Cu")
		(uuid "00000000-0000-4000-8000-000000000004")
		(at 0 0)
		(property "Reference" "D1"
			(at 0 -3 0)
			(layer "F.SilkS")
			(uuid "00000000-0000-4000-8000-000000000005")
			(effects (font (size 1 1) (thickness 0.15)))
		)
''' + PAD + '''	)
@TRACK@)
'''

#: The outline pcbnew 10's GetEffectivePolygon gives this pad (measured on a
#: real board with the same pad, shifted to the origin): the -x side 2.0 mm
#: tall, the +x side 0.8 mm.
EXPECTED = [(-0.5125, -1.0), (0.5125, -0.4), (0.5125, 0.4), (-0.5125, 1.0)]


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  [{detail}]' if detail and not cond else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **k)


def same_ring(a, b, tol=1e-6):
    return len(a) == len(b) and all(math.hypot(p[0] - q[0], p[1] - q[1]) <= tol
                                    for p, q in zip(a, b))


def write(d, name, text):
    path = os.path.join(d, name)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    return evidence(path, name)


def t_parse(d):
    print('A. the one-pad board parses as the trapezoid')
    pad = quiet(parse_kicad_pcb, write(d, 'trap.kicad_pcb', BOARD.replace('@TRACK@', ''))
                ).footprints['D1'].pads[0]
    polys = pad.polygons or []
    check('the trapezoid carries one outline', len(polys) == 1, f'polygons={pad.polygons}')
    check("the outline is pcbnew's trapezoid", bool(polys) and same_ring(polys[0], EXPECTED),
          f'{polys}')
    check('the box is grown to hold it (1.025 x 2.0)',
          (round(pad.size_x, 6), round(pad.size_y, 6)) == (1.025, 2.0),
          f'{pad.size_x} x {pad.size_y}')
    check('shape stays trapezoid', pad.shape == 'trapezoid', pad.shape)
    check('a point at the wide end, outside the old 1.4 mm rect, is copper',
          point_to_pad_distance(-0.5, -0.95, pad) == 0.0)
    d_narrow = point_to_pad_distance(0.5, -0.6, pad)
    check('a point beside the narrow end, inside the old rect, is off the copper',
          d_narrow > 0.15, f'{d_narrow:.4f}')
    ctrl = quiet(parse_kicad_pcb, write(d, 'ctrl.kicad_pcb', BOARD.replace('@TRACK@', '').replace(
        '(rect_delta 0.6 0)', '(rect_delta 0 0)'))).footprints['D1'].pads[0]
    check('a zero delta is the rectangle: no outline, size unchanged',
          ctrl.polygons is None and (ctrl.size_x, ctrl.size_y) == (1.025, 1.4),
          f'{ctrl.polygons} {ctrl.size_x} {ctrl.size_y}')


def t_outline():
    print('B. trapezoid_pad_polygon')
    try:
        from kicad_parser import trapezoid_pad_polygon
    except ImportError as e:
        check('trapezoid_pad_polygon exists', False, str(e))
        return
    base = trapezoid_pad_polygon(0, 0, 1.025, 1.4, 0.6, 0.0, 0.0)
    rot = trapezoid_pad_polygon(5, 3, 1.025, 1.4, 0.6, 0.0, 90.0)
    # KiCad's +90 turns the pad frame's (x, y) to board (y, -x).
    check('a pad at 90 degrees turns about the copper centre',
          same_ring(rot, [(5 + y, 3 - x) for x, y in base]), f'{rot}')
    dy = trapezoid_pad_polygon(0, 0, 2.0, 1.0, 0.0, 0.4, 0.0)
    top = [x for x, y in dy if y < 0]
    bot = [x for x, y in dy if y > 0]
    check('a dy delta widens the +y side (2.4) and narrows the -y side (1.6)',
          abs(max(bot) - min(bot) - 2.4) < 1e-9 and abs(max(top) - min(top) - 1.6) < 1e-9,
          f'{dy}')


def t_paste(d):
    print('C. the paste opening')
    from paste_apertures import _inflated_pad
    pad = quiet(parse_kicad_pcb, os.path.join(d, 'trap.kicad_pcb')).footprints['D1'].pads[0]
    grown = _inflated_pad(pad, 0.1, 0.1)
    holds = all(abs(x - grown.global_x) <= grown.size_x / 2 + 1e-9
                and abs(y - grown.global_y) <= grown.size_y / 2 + 1e-9
                for x, y in (pad.polygons or [[]])[0])
    check('a positive margin is a grown box holding the outline',
          grown.polygons is None and holds, f'{grown.size_x} x {grown.size_y}')
    exact = _inflated_pad(pad, 0.0, 0.0)
    check('zero margin is the copper outline', exact.polygons == pad.polygons)


def t_track(d):
    print('D. a foreign track across the wide end')
    board = write(d, 'trap_track.kicad_pcb', BOARD.replace('@TRACK@', TRACK))
    try:
        run_check([sys.executable, '-X', 'utf8', tool('check_drc.py'), board,
                   '--clearance', '0.2'], refuse='Pad:N1 (D1.1) <-> Seg:N2')
        check('check_drc refuses the track (its edge 0.05 mm inside the copper)', True)
    except AssertionError as e:
        check('check_drc refuses the track (its edge 0.05 mm inside the copper)', False,
              str(e)[-600:])

    pcb = quiet(parse_kicad_pcb, os.path.join(d, 'trap.kicad_pcb'))
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map, GridCoord
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.3,
                          via_size=0.5, via_drill=0.3, grid_step=0.05)
    obs = quiet(build_base_obstacle_map, pcb, cfg, [2])
    coord = GridCoord(cfg.grid_step)
    check('an N2 track centre at (-0.45, -1.15) is blocked (wide end)',
          obs.is_blocked(*coord.to_grid(-0.45, -1.15), 0))
    check('an N2 track centre at (0.45, -0.9) is free (beside the narrow end)',
          not obs.is_blocked(*coord.to_grid(0.45, -0.9), 0))


def main():
    with tempfile.TemporaryDirectory(prefix='t2103_') as d:
        t_parse(d)
        t_outline()
        t_paste(d)
        t_track(d)
    print(f'\n{len(FAILS)} failure(s)' + (': ' + '; '.join(FAILS) if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
