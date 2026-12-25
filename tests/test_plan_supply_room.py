#!/usr/bin/env python3
"""A supply's way in the route step's plan holds the room its width needs (py_router/plan_together.py: NECK, `room_of`, the
supplies' first ways).

  python3 tests/test_plan_supply_room.py

The plan finds a net of a width of its own at the run's track and draws it wide where that fits. Nothing told the other
routes that the ground beside it was wanted: they were laid a pitch from its line, and it stayed a signal's track. The
boards are drawn here, two copper layers, and the plan is the route step's own, run in this process.

1. Between two walls with room for the supply at its width or for a signal beside a narrower one, not for both: the signal goes
   round where the way round is short, and stays beside the supply where it is long.
2. A signal whose pad lies close to the supply and whose other end is under it, on the back: its via is set down outside the
   supply's room.
3. Two supplies whose ways lie side by side: both at their width where there is room for both.
4. The board's edge along a supply's straight way, a little too near for its width: the way lies a cell further off -- at a
   track and clearance of 0.127 mm on a grid of 0.1 as at 0.1. (What the width needs more was counted in millimetres against
   whole cells, and came out a cell short there: such a supply ran along the edge narrow from end to end.)
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
import env_knobs                                                         # noqa: E402
import plan_together as pt                                               # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402

BAD, N = [], [0]
LAYERS = ('F.Cu', 'B.Cu')
TRACK, CLEAR, WIDE, VIA = 0.1, 0.1, 0.5, 0.4


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, pads):
    """a 24 x 20 mm board: `pads` [(x, y, net, size x, size y, layer)], each its own part"""
    U = lambda: str(uuid.uuid4())                                        # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[2] for p in pads}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for k, (x, y, net, sx, sy, layer) in enumerate(pads):
        L += [f'\t(footprint "synth:P" (layer "{layer}") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "R{k}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{layer}") (net {nid[net]} "{net}") (uuid "{U()}"))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (24, 0)), ((24, 0), (24, 20)), ((24, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(L + [')']) + '\n')


def plan(path, nets, wide=('V',), costs=(1.0, 1.0), track=TRACK, clear=CLEAR):
    """the plan of `nets`, those of `wide` asked for WIDE mm -> {net: its result}"""
    old = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_PLAN')}
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            ids = {n.name: i for i, n in pcb.nets.items()}
            cfg = GridRouteConfig(layers=list(LAYERS), clearance=clear, track_width=track, via_size=VIA, via_drill=0.2, grid_step=0.1, board_edge_clearance=0.2,
                                  layer_costs=list(costs), power_net_widths={ids[n]: WIDE for n in wide})
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in nets])
        return {n: (getattr(cfg, '_planned_routes', None) or {}).get(ids[n]) for n in nets}
    finally:
        os.environ.pop('KICAD_PLAN_TOGETHER')
        os.environ.update(old)
        env_knobs.refresh()


def length(segs, thin=False):
    return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs if not thin or s.width < WIDE - 1e-6)


with tempfile.TemporaryDirectory() as tmp:
    f = os.path.join(tmp, 'b.kicad_pcb')
    print('1. room for the width or for both, between two walls')
    for what, end, round_ in (('a short way round is taken', 11.0, True), ('a long one is not', 19.5, False)):
        # (walls over and under the lane at y 10, 0.9 mm apart, from x 6 to 18: a supply 0.5 wide and a track beside it want 1.0;
        # the upper wall ends at y `end`)
        wall = [(12, (10.6 + end) / 2, 'W', 12, end - 10.6, 'F.Cu'), (12, 9.7 - 4.85, 'W2', 12, 9.7, 'F.Cu')]
        ends = [(4, 10, 'V', 0.6, 0.6, 'F.Cu'), (20, 10, 'V', 0.6, 0.6, 'F.Cu'), (3, 10.3, 'A', 0.2, 0.2, 'F.Cu'), (21, 10.3, 'A', 0.2, 0.2, 'F.Cu')]
        board(f, wall + ends)
        got = plan(f, ['V', 'A'], costs=(1.0, -1.0))
        a, v = (got[n]['new_segments'] if got[n] else [] for n in 'AV')
        far = max((max(abs(s.start_y - 10), abs(s.end_y - 10)) for s in a), default=0)
        check(what, bool(a) and bool(v) and (far > 1.0) == round_ and (length(v, thin=True) < 1.0) == round_,
              f'the signal goes {far:.1f} mm aside, {length(v, thin=True):.1f} of {length(v):.1f} mm of the supply thin')

    print('2. a via beside a supply')
    # (a wall under the supply's line: the signal cannot pass to that side on the front)
    board(f, [(1, 10, 'V', 0.6, 0.6, 'F.Cu'), (23, 10, 'V', 0.6, 0.6, 'F.Cu'), (12, 10.5, 'A', 0.2, 0.2, 'F.Cu'), (12, 4, 'A', 0.2, 0.2, 'B.Cu'),
              (12, 7, 'W', 21, 4.2, 'F.Cu'), (3, 17, 'B', 0.3, 0.3, 'F.Cu'), (6, 17, 'B', 0.3, 0.3, 'F.Cu')])
    for what, wide in (('it stands clear of the supply\'s width', ('V',)), ('(control: with no width asked for, nearer)', ())):
        got = plan(f, ['V', 'A', 'B'], wide=wide)
        vias, v = got['A']['new_vias'], got['V']['new_segments']
        off = min((abs(q.y - s.start_y) for q in vias for s in v if min(s.start_x, s.end_x) <= q.x <= max(s.start_x, s.end_x)), default=0)
        check(what, len(vias) == 1 and (off >= WIDE / 2 + CLEAR + VIA / 2 - 1e-6) == bool(wide) and (not wide or length(v, thin=True) < 0.2),
              f'{off:.2f} mm from its line' + (f', {length(v, thin=True):.1f} mm of the supply thin' if wide else ''))

    print('3. two supplies side by side')
    # (their pads 0.4 mm apart in y: straight ways a signal's pitch apart would do for two tracks, not for two supplies)
    ends = [(2, 9.5, 'V', 0.6, 0.6, 'F.Cu'), (22, 9.9, 'V', 0.6, 0.6, 'F.Cu'), (3.5, 10.3, 'U', 0.6, 0.6, 'F.Cu'), (20.5, 10.7, 'U', 0.6, 0.6, 'F.Cu')]
    board(f, ends)
    got = plan(f, ['V', 'U'], wide=('V', 'U'), costs=(1.0, -1.0))
    thin = [length(got[n]['new_segments'], thin=True) if got[n] else -1 for n in 'VU']
    check('both at their width', all(0 <= q < 0.3 for q in thin), f'{thin[0]:.1f} and {thin[1]:.1f} mm thin')

    print('4. the edge a little too near')
    board(f, [(3, 0.4, 'V', 0.6, 0.6, 'F.Cu'), (21, 0.4, 'V', 0.6, 0.6, 'F.Cu'), (3, 17, 'B', 0.3, 0.3, 'F.Cu'), (6, 17, 'B', 0.3, 0.3, 'F.Cu')])
    for size in (0.1, 0.127):
        v = plan(f, ['V', 'B'], costs=(1.0, -1.0), track=size, clear=size)['V']['new_segments']
        check(f'track and clearance {size} mm: at its width all along', length(v, thin=True) < 0.5, f'{length(v, thin=True):.1f} of {length(v):.1f} mm thin')

print('5. the ground a route reaches past its own')
import numpy as np                                                          # noqa: E402
from scipy import ndimage                                                   # noqa: E402
rng, off = np.random.default_rng(1), 0
for r in (1.0, 1.42, 2.24, 3.0, 4.2):
    d = np.arange(-math.ceil(r), math.ceil(r) + 1)
    disc = (d[:, None] ** 2 + d[None, :] ** 2 <= r * r + 1e-9)[None]
    for shape, share in (((2, 40, 50), 0.02), ((3, 7, 9), 0.3), ((1, 3, 30), 0.1)):
        m = rng.random(shape) < share
        off += int((pt._spread(m, disc) != ndimage.binary_dilation(m, disc)).sum())
check('a row of the disc at a time, the same cells as the plain dilation', off == 0, f'{off} cells apart')

print(f'{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
