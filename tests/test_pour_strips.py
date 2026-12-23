#!/usr/bin/env python3
"""A strip of ground for each piece of a pour that hangs by too little (pour_strips.py), on small boards of two signal
layers and a ground plane.

1. A rail's pour cut in two, the smaller piece's four loads on one signal-width track: it gets a strip, a track a load
   wide, from a via of the one piece to a via of the other, and the net is in one piece with it.
2. Held by a track as wide as its loads ask, or with the one load its own track serves: not asked.
3. The way over the ground plane would be the shortest: the plane is left alone.
4. Another net's ground across the way: idle, it is taken; where that net hangs together by it, it is not, over the
   strip's whole width, and the strip goes round it, or there is none. What a strip leaves of that ground beside it holds
   nothing together where it is too narrow for KiCad to fill, or so near that its filler and the model may differ.
5. What the pieces are read off: two components of one fill that meet are two, on the raster too.
6. The step itself: the board as it was and the strips as zones over the others, its project beside it.

    python3 tests/test_pour_strips.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from synth import make_net, make_pad, make_pcb, make_seg, make_via   # noqa: E402
from kicad_parser import BoardInfo, Zone, parse_kicad_pcb            # noqa: E402
import pour_strips as PS                                             # noqa: E402

FAILS = []
GND, RAIL, SIG, OTHER = 1, 2, 3, 4
NAMES = {GND: 'GND', RAIL: 'VCC', SIG: 'S', OTHER: 'VDD'}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    if not ok:
        FAILS.append(what)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def zone(net, layer, box, priority=0):
    return Zone(net_id=net, net_name=NAMES[net], layer=layer, polygon=rect(*box), clearance=0.1, min_thickness=0.1,
                priority=priority)


def board(segs=(), zones=(), vias=(), pads=()):
    """40 x 20 mm; the rail poured on In2 left and right of a signal's track down the middle, four loads each side with a
    via each; ground whole on In1, and the background of B"""
    by = {n: [] for n in NAMES}
    v = list(vias)
    for k, x in enumerate((6, 8, 10, 12, 28, 30, 32, 34)):
        by[RAIL].append(make_pad(RAIL, x, 10, ref=f'C{k}', net_name='VCC', layers=('F.Cu',)))
        v.append(make_via(x, 10, net_id=RAIL, size=0.4, drill=0.2))
    for net, x, y, layer in pads:
        by[net].append(make_pad(net, x, y, ref=f'P{len(by[net])}{net}', net_name=NAMES[net], layers=(layer,)))
    box = (0.5, 0.5, 39.5, 19.5)
    z = [zone(GND, 'In1.Cu', box), zone(GND, 'B.Cu', box), zone(GND, 'In2.Cu', box), zone(RAIL, 'In2.Cu', (4, 6, 19, 14), 5),
         zone(RAIL, 'In2.Cu', (21, 6, 34.8, 14), 6), *zones]
    by[GND].append(make_pad(GND, 2, 2, ref='J1', net_name='GND', layers=('*.Cu',), drill=0.8, size_x=1.4, size_y=1.4, pad_type='thru_hole'))
    return make_pcb(nets={n: make_net(n, s) for n, s in NAMES.items()}, pads_by_net=by, vias=v, zones=z, segments=list(segs),
                    board_info=BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'}, copper_layers=LAYERS,
                                         board_bounds=(0, 0, 40, 20)))


def thin(w=0.1):
    return make_seg(12, 10, 28, 10, layer='F.Cu', net_id=RAIL, width=w)


def ask(pcb, **kw):
    kw.setdefault('track', 0.1)
    kw.setdefault('open_layers', ['In2.Cu', 'B.Cu'])
    return PS.join(pcb, say=lambda *_a: None, **kw)


print('1. a rail in two pieces')
strips, rows, b = ask(board([thin()]))
expect(len(strips) == 1 and rows[0]['held_by'] == 0.1 and rows[0]['needs'] == 0.4 and rows[0]['strip']['width'] == 0.4,
       f'one strip, four tracks wide for its four loads ({rows})')
n, layer, poly, prio = strips[0]
expect(n == RAIL and layer in ('In2.Cu', 'B.Cu') and prio > 6, f'its net, a layer of tracks, over every pour ({layer}, {prio})')
state = b.groups(RAIL, b.own)
expect(len(PS.pieces(b, RAIL, state)) == 1, 'the net in one piece with it')
xs = [x for x, _ in poly]
expect(11.7 < min(xs) < 11.9 and 28.1 < max(xs) < 28.3, f'from the middle of the nearest via to that of the nearest ({min(xs):.2f} .. {max(xs):.2f})')

print('2. served as it is')
expect(ask(board([thin(0.4)]))[:2] == ([], []), 'a track as wide as four loads ask')
one = board([thin()], pads=[(OTHER, 20, 3, 'F.Cu'), (OTHER, 24, 3, 'F.Cu')], vias=[make_via(20, 3, net_id=OTHER), make_via(24.6, 3, net_id=OTHER)],
            zones=[zone(OTHER, 'In2.Cu', (19, 2, 21, 4), 7), zone(OTHER, 'In2.Cu', (23, 2, 25, 4), 8)],
            )
one.segments += [make_seg(20, 3, 24.6, 3, layer='F.Cu', net_id=OTHER, width=0.1)]
expect([r['net'] for r in ask(one)[1]] == ['VCC'], "a piece of one load on its own track")

print('3. the ground plane')
wall = [make_seg(20, 0.1, 20, 19.9, layer=l, net_id=SIG, width=0.2) for l in ('In2.Cu', 'B.Cu')]
strips, rows, _b = ask(board([thin(), *wall]))
expect(strips == [] and rows[0]['strip'] is None, f'no way on the layers of tracks: none, the plane as it is ({rows})')
expect(len(ask(board([thin(), *wall]), open_layers=['In1.Cu', 'In2.Cu', 'B.Cu'])[0]) == 1, '...a strip there where it is said to be no plane')

print("4. another net's ground")
top, low = (20, 4), (20, 16)
bar = zone(OTHER, 'In2.Cu', (19.2, 3, 20.8, 17), 9)
idle = board([thin(), *wall[1:]], zones=[bar])
strips, rows, _b = ask(idle)
expect(len(strips) == 1 and strips[0][1] == 'In2.Cu' and rows[0]['kept_off'] == [], f'idle: taken ({rows})')
needed = dict(zones=[bar], vias=[make_via(*top, net_id=OTHER, size=.4, drill=.2), make_via(*low, net_id=OTHER, size=.4, drill=.2)],
              pads=[(OTHER, *top, 'F.Cu'), (OTHER, *low, 'F.Cu')])
strips, rows, b = ask(board([thin(), *wall[1:]], **needed))
expect(rows[0]['kept_off'] == [['In2.Cu', ['VDD']]] and len(strips) == 1, f'what holds a net together: kept off, another way found ({rows})')
ys = [y for _x, y in strips[0][2]] if strips else [10]
expect(min(ys) < 3 or max(ys) > 17, f'...round it ({min(ys):.1f} .. {max(ys):.1f})')
of = b.groups(OTHER, b.own)[0]
expect(of[('v', 20, 4)] == of[('v', 20, 16)], '...and that net as whole as it was')
shut = [make_seg(18, y, 22, y, layer='In2.Cu', net_id=SIG, width=0.2) for y in (2.9, 17.1)] + \
       [make_seg(20, a, 20, c, layer='In2.Cu', net_id=SIG, width=0.2) for a, c in ((0.1, 2.9), (17.1, 19.9))]
strips, rows, _b = ask(board([thin(), *wall[1:], *shut], **needed))
expect(strips == [] and rows[0]['strip'] is None, f'no way round: none ({rows})')

neck = dict(needed, zones=[zone(OTHER, 'In2.Cu', (19.7, 3, 20.3, 17), 9)])
b = PS.Board(board([thin()], **neck), ['In2.Cu', 'B.Cu'])
base = {n: b.groups(n, b.own) for n in b.nets}
for right, left_, want in ((20.02, 0.18, set()), (20.08, 0.12, {OTHER}), (20.14, 0.06, {OTHER})):
    _strip, _now, parted = PS.lay(b, RAIL, 'In2.Cu', rect(15, 8, right, 12), base)
    expect(parted == want, f"{left_} mm of a 0.6 mm neck left, 0.1 the least a fill may be: {'parted' if want else 'whole'} ({parted})")

print('5. two components that meet')
import numpy as np                                                  # noqa: E402
parts = np.array([[1, 1, 2, 2], [1, 1, 2, 2], [0, 1, 0, 2]])
parts[PS._seams(parts)] = 0
from scipy import ndimage                                           # noqa: E402
lab, k = ndimage.label(parts > 0, structure=np.ones((3, 3)))
expect(k == 2 and lab[0, 0] != lab[0, 3] and (parts == 1).sum() == 5, f'apart, the one of them whole ({parts.tolist()})')
expect(not PS._seams(np.array([[1, 1, 0, 2, 2]])).any(), 'two with a gap between: as they are')

print('6. the step')
src = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
with tempfile.TemporaryDirectory() as tmp:
    out = os.path.join(tmp, 'o.kicad_pcb')
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'pour_strips.py'), src, out], capture_output=True, text=True)
    said = [json.loads(ln[len('POUR_STRIPS: '):]) for ln in r.stdout.splitlines() if ln.startswith('POUR_STRIPS: ')]
    expect(r.returncode == 0 and len(said) == 1, f'exit 0 and one line of what was done ({r.stderr[-200:]})')
    a, z = parse_kicad_pcb(src), parse_kicad_pcb(out)
    expect(len(z.zones) == len(a.zones) + said[0]['strips'] and len(z.segments) == len(a.segments) and len(z.vias) == len(a.vias),
           f"the strips its only change ({said[0]['strips']})")
    expect(os.path.exists(out[:-3] + 'pro') == os.path.exists(src[:-3] + 'pro'), 'its project beside it')

print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
sys.exit(1 if FAILS else 0)
