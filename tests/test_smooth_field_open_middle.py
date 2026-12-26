#!/usr/bin/env python3
"""The smoother's fine-pitch guard covers what lies within an escape via of the
pads, not the empty middle of a quad package.

Four tracks crossed under a 64-pin QFP (0.5 mm pitch) as one-cell staircases.
Straightening them saves no length, and #958 refuses an equal-length change
anywhere in the package's box, so all 1171 steps shipped, most of them on the
other side of the board, up to 5 mm from the nearest pin.

  1. a staircase through the open middle is straightened;
  2. beside the pins it is kept (#958);
  3. between the pads of a full array it is kept, in the centre too.

    python3 tests/test_smooth_field_open_middle.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import BoardInfo, Footprint, Net                 # noqa: E402
from routing_config import GridRouteConfig                         # noqa: E402
from pcb_modification import smooth_octolinear_chains              # noqa: E402
from synth import make_pad, make_pcb, make_seg                     # noqa: E402

fails = []


def check(name, ok, detail=''):
    print(('PASS' if ok else 'FAIL') + f': {name}' + (f' -- {detail}' if detail else ''))
    if not ok:
        fails.append(name)


def qfp():
    """64 pins, 0.5 mm pitch, rows 5.7 mm from the centre (20, 20)"""
    pads = []
    for k in range(16):
        u = -3.75 + 0.5 * k
        for x, y, sx, sy in ((u, -5.7, 0.3, 1.5), (u, 5.7, 0.3, 1.5), (-5.7, u, 1.5, 0.3), (5.7, u, 1.5, 0.3)):
            pads.append(make_pad(100 + len(pads), 20 + x, 20 + y, num=str(len(pads) + 1),
                                 local_x=x, local_y=y, size_x=sx, size_y=sy))
    return pads


def bga():
    return [make_pad(100 + 10 * i + j, 17.75 + 0.5 * i, 17.75 + 0.5 * j, num=f'{i}_{j}', local_x=-2.25 + 0.5 * i,
                     local_y=-2.25 + 0.5 * j, size_x=0.25, size_y=0.25) for i in range(10) for j in range(10)]


def legs_after(pads, x, y, n=20, layer='B.Cu'):
    """a one-cell staircase of n steps from (x, y) down the board: segments left"""
    segs, step = [], 0.025
    for _ in range(n):
        segs += [make_seg(x, y, x + step, y + step, layer=layer), make_seg(x + step, y + step, x + step, y + 2 * step, layer=layer)]
        x, y = x + step, y + 2 * step
    by_net = {}
    for p in pads:
        by_net.setdefault(p.net_id, []).append(p)
    fp = Footprint(reference='U1', footprint_name='T', x=20.0, y=20.0, rotation=0.0, layer='F.Cu', pads=pads)
    pcb = make_pcb(pads_by_net=by_net, nets={1: Net(1, '/T'), **{p.net_id: Net(p.net_id, f'/N{p.net_id}') for p in pads}},
                   footprints={'U1': fp}, segments=segs,
                   board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, board_bounds=(0, 0, 40, 40), copper_layers=['F.Cu', 'B.Cu']))
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.15, grid_step=step)
    cfg.via_size = 0.6
    smooth_octolinear_chains([], pcb, {1}, clearance=0.15, config=cfg)
    return len([s for s in pcb.segments if s.net_id == 1])


n = legs_after(qfp(), 19.8, 19.5)
check('the open middle of a QFP: straightened', n <= 3, f'{n} of 40 segments left')
n = legs_after(qfp(), 19.8, 14.9)
check('beside its pins: kept', n >= 30, f'{n} of 40 segments left')
n = legs_after(bga(), 19.8, 19.5)
check('the centre of a full array: kept', n >= 30, f'{n} of 40 segments left')

print('\n' + (f"FAILED: {', '.join(fails)}" if fails else 'All passed'))
sys.exit(1 if fails else 0)
