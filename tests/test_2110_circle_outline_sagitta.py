#!/usr/bin/env python3
"""A copper circle is read to within 5 um of its curve, not as a 16-gon (#2110).

The parser drew every copper `gr_circle` / `fp_circle` as an inscribed
16-gon, whose chord midpoints sit 1.9% of r inside the real edge. A via
facing a chord midpoint of a 1.6 mm circle read 0.203 mm off the chords
while KiCad measures 0.172 mm to the circle, so at clearance 0.2 the router
placed it and check_drc graded it clean. The outline is now
`circle_outline_points`: inscribed, a sagitta of at most 5 um, at least 16
vertices and a multiple of 8.

Checks:
  A. circle_outline_points over a range of radii: inscribed, sagitta <= 5 um,
     n a multiple of 8 and >= 16, a vertex at every 45 degrees, and the same n
     for radii that differ below 1 um
  B. the issue's board -- a repository board plus one filled, net-tagged
     copper circle, and a foreign via 0.172 mm from it facing what was a chord
     midpoint: the parsed outline is within 5 um of the true gap, check_drc
     refuses the via, and the obstacle map blocks a via at that site
  C. an fp_circle in a rotated footprint: the same sagitta bound

    python3 tests/test_2110_circle_outline_sagitta.py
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

FAILS = []
EPS = 0.005


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  [{detail}]' if detail and not cond else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **k)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def max_sagitta(segs, cx, cy, r):
    """Worst gap between a chord's midpoint and the true circle."""
    return max(r - math.hypot((s.start_x + s.end_x) / 2 - cx, (s.start_y + s.end_y) / 2 - cy)
               for s in segs)


def t_helper():
    print('A. circle_outline_points')
    try:
        from kicad_parser import circle_outline_points
    except ImportError as e:
        check('circle_outline_points exists', False, str(e))
        return
    for r in (0.05, 0.3, 1.0, 1.6, 5.0, 20.0, 400.0):
        pts = circle_outline_points(3.0, -2.0, r)
        n = len(pts)
        on = max(abs(math.hypot(x - 3.0, y + 2.0) - r) for x, y in pts)
        sag = r * (1 - math.cos(math.pi / n))
        check(f'r={r}: n={n} is a multiple of 8, >= 16, <= 512', n % 8 == 0 and 16 <= n <= 512)
        check(f'r={r}: inscribed (every vertex on the circle)', on < 1e-9, f'{on}')
        check(f'r={r}: sagitta {sag * 1000:.2f} um <= 5 um (or the 512 cap)',
              sag <= EPS + 1e-12 or n == 512, f'{sag}')
        angles = {round(math.degrees(math.atan2(y + 2.0, x - 3.0)) % 360, 6) for x, y in pts}
        check(f'r={r}: a vertex at every 45 degrees',
              all(any(abs(a - b) < 1e-6 or abs(a - b - 360) < 1e-6 for b in angles)
                  for a in range(0, 360, 45)))
    check('radii differing below 1 um pick the same n (both parse paths agree)',
          len(circle_outline_points(0, 0, 1.6)) == len(circle_outline_points(0, 0, 1.6 + 3e-7))
          == len(circle_outline_points(0, 0, 1.6 - 3e-7)))


#: The filled B.Cu circle: radius 1.6, stroke 0.1, net DPB_N. Seen from its
#: centre the via at (15.4, 13.0) lies at 191.25 degrees, the middle of a side
#: of the old 16-gon, 0.172 mm from the copper (KiCad's measurement).
CX, CY, R = 17.4322, 13.4042, 1.6
VIA = (15.4, 13.0, 0.5)
CIRCLE = ('\t(gr_circle\n\t\t(center %.4f %.4f)\n\t\t(end %.4f %.4f)\n\t\t(stroke\n'
          '\t\t\t(width 0.1)\n\t\t\t(type default)\n\t\t)\n\t\t(fill yes)\n'
          '\t\t(layers "B.Cu" "B.Mask")\n\t\t(net "DPB_N")\n'
          '\t\t(uuid "11111111-2222-4333-8444-555555555555")\n\t)\n' % (CX, CY, CX + R, CY))
VIA_BLOCK = ('\t(via\n\t\t(at %.6f %.6f)\n\t\t(size %g)\n\t\t(drill 0.3)\n'
             '\t\t(layers "F.Cu" "B.Cu")\n\t\t(net "DPA_P")\n'
             '\t\t(uuid "e68ae778-e201-4988-b71c-3d9508972ed7")\n\t)\n' % VIA)


def write_board(d, name, extra):
    with open(os.path.join(ROOT, 'kicad_files', 'cap_chain.kicad_pcb'), encoding='utf-8') as f:
        t = f.read()
    i = t.rindex('\t(embedded_fonts')
    path = os.path.join(d, name)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(t[:i] + extra + t[i:])
    return evidence(path, name)


def t_board(d):
    print('B. the filled copper circle beside a foreign via')
    from kicad_parser import parse_kicad_pcb
    board = write_board(d, 'circle_via.kicad_pcb', CIRCLE + VIA_BLOCK)
    pcb = quiet(parse_kicad_pcb, board)
    circ = [s for s in pcb.segments if getattr(s, 'graphic_kind', '') == 'circle']
    check('the circle parses', bool(circ))
    if not circ:
        return
    sag = max_sagitta(circ, CX, CY, R)
    check(f'its chords sit within 5 um of the curve ({sag * 1000:.1f} um)', sag <= EPS + 1e-9)
    vx, vy, vs = VIA
    rest = circ[0].width / 2 + vs / 2
    chord = min(seg_dist(vx, vy, s.start_x, s.start_y, s.end_x, s.end_y) for s in circ) - rest
    true = math.hypot(vx - CX, vy - CY) - R - rest
    check(f'the via reads {chord:.4f} mm off the chords, true {true:.4f} mm (within 5 um)',
          chord - true <= EPS + 1e-9)
    try:
        run_check([sys.executable, '-X', 'utf8', tool('check_drc.py'), board, '--clearance', '0.2'],
                  refuse='Via:DPA_P <-> Seg:DPB_N')
        check('check_drc refuses the via 0.172 mm from the circle', True)
    except AssertionError as e:
        check('check_drc refuses the via 0.172 mm from the circle', False, str(e)[-600:])

    print('   the obstacle map at that site')
    board2 = write_board(d, 'circle.kicad_pcb', CIRCLE)
    pcb2 = quiet(parse_kicad_pcb, board2)
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map, GridCoord, build_layer_map
    from routing_context import prepare_obstacles_inplace
    n2i = {n.name: i for i, n in pcb2.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, via_size=0.5,
                          via_drill=0.3, grid_step=0.1)
    nets = [n2i['DPA_P']]
    obs = quiet(build_base_obstacle_map, pcb2, cfg, nets)
    quiet(prepare_obstacles_inplace, obs, pcb2, cfg, nets[0], nets, [], {},
          build_layer_map(cfg.layers), {})
    coord = GridCoord(cfg.grid_step)
    check('a DPA_P via at (15.4, 13.0) is blocked', obs.is_via_blocked(*coord.to_grid(vx, vy)))
    check('a DPA_P via one cell further out (15.3, 13.0) is not',
          not obs.is_via_blocked(*coord.to_grid(15.3, 13.0)))


FP = '''	(footprint "test:RING"
		(layer "F.Cu")
		(uuid "22222222-2222-4333-8444-555555555555")
		(at 40 30 37)
		(property "Reference" "RING1"
			(at 0 -4 0)
			(layer "F.SilkS")
			(uuid "22222222-2222-4333-8444-555555555556")
			(effects (font (size 1 1) (thickness 0.15)))
		)
		(pad "1" smd rect
			(at 0 0 37)
			(size 0.5 0.5)
			(layers "F.Cu" "F.Mask")
			(uuid "22222222-2222-4333-8444-555555555557")
		)
		(fp_circle
			(center 0.5 0)
			(end 3.5 0)
			(stroke (width 0.2) (type solid))
			(fill no)
			(layer "F.Cu")
			(uuid "22222222-2222-4333-8444-555555555558")
		)
	)
'''


def t_fp(d):
    print('C. an fp_circle in a rotated footprint')
    from kicad_parser import parse_kicad_pcb
    pcb = quiet(parse_kicad_pcb, write_board(d, 'fp_circle.kicad_pcb', FP))
    circ = [s for s in pcb.segments
            if getattr(s, 'graphic_kind', '') == 'circle' and s.owner_ref == 'RING1']
    check('the fp_circle parses', bool(circ))
    if circ:
        cx, cy, r = circ[0].graphic_circle
        check('its centre is the transformed one', abs(r - 3.0) < 1e-9
              and math.hypot(cx - (40 + 0.5 * math.cos(math.radians(37))),
                             cy - (30 - 0.5 * math.sin(math.radians(37)))) < 1e-6,
              f'{circ[0].graphic_circle}')
        sag = max_sagitta(circ, cx, cy, r)
        check(f'its chords sit within 5 um of the curve ({sag * 1000:.1f} um, '
              f'{len(circ)} segments)', sag <= EPS + 1e-9)


def main():
    t_helper()
    with tempfile.TemporaryDirectory(prefix='t2110_') as d:
        t_board(d)
        t_fp(d)
    print(f'\n{len(FAILS)} failure(s)' + (': ' + '; '.join(FAILS) if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
