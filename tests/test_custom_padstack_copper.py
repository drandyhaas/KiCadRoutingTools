#!/usr/bin/env python3
"""A padstack layer drawn as a custom shape is read as it is drawn.

KiCad 9 lets a pad have other copper on each layer. A row of through-hole pads that are an oval on the front and, for the soldering
side, a wider rect with bulging ends on the back was read as an OVAL of the back's anchor size: short of the copper by 0.27 mm at
each end and at the corners. The obstacle map and check_drc read the same pad, so tracks were laid through the copper and graded
clean; KiCad reported them as shorts. The pad is drawn here with its numbers, and what is asked is measured against the DRAWING:

  1. each layer's copper, at several turns and with an offset;
  2. check_drc: a track on the back across the bulge is a violation, the same track on the front is none, a via there is one;
  3. route.py lays a track past the pad clear of the bulge;
  4. a track that ends in the bulge is joined on the back and open on the front.

    python3 tests/test_custom_padstack_copper.py
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from check_connected import check_net_connectivity                      # noqa: E402
from check_drc import point_to_pad_distance, run_drc                    # noqa: E402
from kicad_parser import pad_on_layer, parse_kicad_pcb                  # noqa: E402
from run_utils import evidence                                          # noqa: E402

FAILS = []
CLEARANCE, WIDTH = 0.2, 0.2
#: The back's copper: the anchor rect and the ends' arcs, through (HX, +-HY) and (REACH, 0).
HX, HY, REACH = 1.3208, 0.889, 1.592116
RADIUS = (HY ** 2 + (REACH - HX) ** 2) / (2 * (REACH - HX))


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def pad(net, turn=0, offset=''):
    return f'''  (pad "1" thru_hole oval (at 0 0 {turn}) (size 2.54 1.27) (drill 0.889{offset}) (layers "*.Cu" "*.Mask")
   (remove_unused_layers no) (net "{net}") (uuid "00000000-0000-0000-0000-0000000000a1")
   (padstack (mode custom) (layer "B.Cu" (shape custom) (size {2 * HX} {2 * HY}) (options (anchor rect))
    (primitives (gr_poly (pts (xy {HX} -{HY}) (arc (start -{HX} -{HY}) (mid -{REACH} 0) (end -{HX} {HY}))
     (arc (start {HX} {HY}) (mid {REACH} 0) (end {HX} -{HY}))) (width 0) (fill yes))))))
'''


def board(td, name, pads, copper=''):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n'
                 ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n'
                 ' (setup (pad_to_mask_clearance 0))\n (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n')
        for i, (x, y, text) in enumerate(pads):
            fh.write(f' (footprint "t:p" (layer "F.Cu") (uuid "f{i}") (at {x} {y}) (property "Reference" "P{i}" (at 0 0) (layer "F.SilkS"))\n{text} )\n')
        fh.write(copper + ')\n')
    return evidence(path, 'a board with the pad')


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def drawn(x, y, layer):
    """Distance from (x, y) in the pad's own frame to its copper as drawn on LAYER, 0 inside."""
    x, y = abs(x), abs(y)
    if layer == 'F.Cu':                                             # an oval 2.54 x 1.27: a line and a radius
        return max(0.0, math.hypot(max(x - 0.635, 0.0), y) - 0.635)
    rect = math.hypot(max(x - HX, 0.0), max(y - HY, 0.0))
    if x > HX and y <= HY * (x - (REACH - RADIUS)) / (HX - (REACH - RADIUS)):
        return max(0.0, math.hypot(x - (REACH - RADIUS), y) - RADIUS)       # (off the bulge itself)
    return rect


def track(x0, y0, x1, y1, layer, net):
    return f' (segment (start {x0} {y0}) (end {x1} {y1}) (width {WIDTH}) (layer "{layer}") (net "{net}") (uuid "t{layer[0]}"))\n'


def shapes(td):
    print("1. each layer's copper")
    # KiCad: the pad's offset is that of the layers without an entry; the back has one, which names no offset
    for turn, offset in ((0, ''), (90, ''), (30, ''), (30, ' (offset 0.4 -0.2)')):
        p = parse(board(td, f's{turn}{len(offset)}', [(15, 10, pad('A', turn, offset))])).footprints['P0'].pads[0]
        c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        for layer in ('F.Cu', 'B.Cu'):
            q, worst, short = pad_on_layer(p, layer), 0.0, 0.0
            dx, dy = (0.4, -0.2) if offset and layer == 'F.Cu' else (0.0, 0.0)
            for i in range(-30, 31):
                for j in range(-20, 21):
                    x, y = i * 0.1, j * 0.1
                    at = (15 + (x + dx) * c + (y + dy) * s, 10 - (x + dx) * s + (y + dy) * c)
                    want = drawn(x, y, layer)
                    worst = max(worst, abs(point_to_pad_distance(*at, q) - want))
                    short = max(short, point_to_pad_distance(*at, p) - want)
            expect(worst < 0.006 and short < 0.006,
                   f'turned by {turn}{" with an offset" if offset else ""}, {layer}: off the drawing by {worst * 1000:.1f} um; '
                   f"the pad's own model short of it by {max(short, 0) * 1000:.1f} um")


def grade(td):
    print('2. a track and a via at the end of the pad')
    for layer, want in (('B.Cu', 1), ('F.Cu', 0)):                  # 1.65 off the centre: past the front's oval by 0.28
        path = board(td, f'd{layer[0]}', [(15, 10, pad('A'))], track(16.65, 7, 16.65, 13, layer, 'B'))
        with contextlib.redirect_stdout(io.StringIO()):
            got = [v['type'] for v in run_drc(path, clearance=0.1, quiet=True, print_summary=False)]
        expect(got == ['pad-segment'] * want, f'{layer}: {got}')
    path = board(td, 'dv', [(15, 10, pad('A'))], ' (via (at 16.8 10) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net "B") (uuid "v1"))\n')
    with contextlib.redirect_stdout(io.StringIO()):
        got = [v['type'] for v in run_drc(path, clearance=0.1, quiet=True, print_summary=False)]
    expect('pad-via' in got, f'a via: {got}')


def route(td):
    print('3. the router keeps off it')
    end = '  (pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "B.Cu") (net "B") (uuid "e{}"))\n'
    path = board(td, 'r', [(15, 10, pad('A')), (16.65, 4, end.format(1)), (16.65, 16, end.format(2))])
    out = os.path.join(td, 'routed.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), path, out, '--nets', 'B', '--layers', 'B.Cu',
                        '--clearance', str(CLEARANCE), '--track-width', str(WIDTH)], capture_output=True, text=True, timeout=300)
    if r.returncode or not os.path.exists(out):
        raise SystemExit(f'BROKEN TEST: route.py exited {r.returncode}: {(r.stdout + r.stderr)[-600:]}')
    segs = [s for s in parse(out).segments if not s.graphic]
    near = min(drawn(s.start_x + (s.end_x - s.start_x) * k / 200 - 15, s.start_y + (s.end_y - s.start_y) * k / 200 - 10, 'B.Cu') - s.width / 2
               for s in segs for k in range(201))
    expect(near > CLEARANCE - 0.006, f'{len(segs)} tracks, {near:.3f} mm from the copper as drawn (clearance {CLEARANCE})')


def joins(td):
    print('4. a track that ends in the bulge')
    for layer, want in (('B.Cu', True), ('F.Cu', False)):
        far = f'  (pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "{layer}") (net "A") (uuid "j1"))\n'
        pcb = parse(board(td, f'j{layer[0]}', [(15, 10, pad('A')), (22, 10, far)], track(22, 10, 16.5, 10, layer, 'A')))
        net = next(i for i, n in pcb.nets.items() if n.name == 'A')
        got = check_net_connectivity(net, pcb.segments, [], pcb.pads_by_net[net], [], pcb_data=pcb)['connected']
        expect(got is want, f'{layer}: {"joined" if got else "open"}')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        shapes(tmp)
        grade(tmp)
        route(tmp)
        joins(tmp)
    print(f'\n{len(FAILS)} FAILED' if FAILS else '\nPASS')
    sys.exit(1 if FAILS else 0)
