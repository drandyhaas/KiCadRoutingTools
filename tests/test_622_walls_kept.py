#!/usr/bin/env python3
"""The layer walls of a bus's lanes, kept from one solve to the next for all processes of a run (awx/whole_cells.walls).

  python3 tests/test_622_walls_kept.py

Five lanes and a pair across a window of four layers, boxes of copper in their way, others' vias, stubs of their own.
1. asked again: the same walls and the same places for a via, no space cut again; what a caller does to one answer is not
   in the next;
2. any one thing changed that they are read from: what a process says that never saw the first.
"""
import atexit
import copy
import glob
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace as NS

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import kicad_parser  # noqa: E402
import whole_cells as WC  # noqa: E402

BAD, N, CUT = [], [0], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


class Free(WC.Free):
    def __init__(self, *a):
        CUT[0] += 1
        super().__init__(*a)


WC.Free = Free
FOLDER = os.environ[kicad_parser.PARSE_STORE] = tempfile.mkdtemp()              # (the run's)
atexit.register(shutil.rmtree, FOLDER, ignore_errors=True)
WC.whole_passages.fixed_copper = lambda ctx, *_a: (ctx.fixed, None)
WC.whole_passages.window = lambda ctx, *_a: ctx.win
WC.board_rules.standing_holes = lambda ctx: ctx.holes

rng = np.random.default_rng(74)
LANES = [f'D{i}' for i in range(5)] + ['CK']
box = lambda x, y, w, h, ls, lab: (float(x), float(y), float(x + w), float(y + h), frozenset(ls), lab)                    # noqa: E731
its = [box(6 + 3 * k, -2, 0.3, 7, {k}, f'track T{k}') for k in range(4)] + [          # (a track across the lanes on each layer, none on two at one place)
    box(0.1, 0.1, 1.4, 0.5, range(4), 'via V0'),                                       # (beside the way out of D0, whose via stands clear of it)
    box(19.9, 0.75, 0.2, 0.6, range(4), 'pad R1'),                                     # (over D1's berth: a way out along the lane, none up)
    box(-0.5, 1.4, 1.5, 0.2, {0}, 'pad R2'), box(19.0, 1.5, 1.5, 0.2, {1}, 'pad R3'),            # (D3's tooth shut in on one layer, its berth on another)
    box(17.0, 1.4, 0.3, 1.2, {2}, 'track T4')] + [                                      # (a way round it 0.8 mm off D4)
    box(x, y, 0.3, 0.2, range(4), f'pad R{k + 4}') for k, (x, y) in enumerate(zip(rng.uniform(2, 18, 40), rng.uniform(-1, 4, 40)))]
line = lambda i: np.array([(x, x, 0.5 * i + 0.1 * np.sin(x)) for x in np.arange(0, 20.01, 0.1)])                           # noqa: E731
SAID = dict(
    ctx=NS(fixed=its, win=(-1.0, -2.0, 21.0, 5.0), holes=[(6.0, 0.5, 1.9, 90, 'via GND')], cfg=NS(grid_step=0.05), pairs={'CK': ('CK_P', 'CK_N')},
           byname={**{n: (i + 1, None) for i, n in enumerate(LANES)}, 'CK_P': (7, None), 'CK_N': (8, None)},
           ends={n: ((0.0, 0.5 * i), (20.0, 0.5 * i + 0.1)) for i, n in enumerate(LANES)}, tooth_dir={n: (1.0, 0.0) for n in LANES}, stub_dir={n: (-1.0, 0.0) for n in LANES},
           base_segments=[NS(net_id=i + 1, start_x=-0.5, start_y=0.5 * i, end_x=0.0 if i else 3.0, end_y=0.5 * i, width=0.1 if i else 2.5) for i in range(5)],
           base_vias=[NS(net_id=90, x=0.7, y=0.4, size=0.45), NS(net_id=2, x=10.0, y=0.4, size=0.45)]),
    Fr=NS(M=list(LANES)), LNAME=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], refs={n: line(i) for i, n in enumerate(LANES)}, entry={n: 0.0 for n in LANES}, end={n: 20.0 for n in LANES},
    ends=[(n, e) for n in LANES for e in (0, 1)], trk=0.1, clr=0.1, via=0.45, pitch=0.25, band=1.5)


def walls(said):
    sites = {}
    return WC.walls(**said, sites=sites), sites


def fresh(said):
    forget()
    return walls(said)


def forget():
    for f in glob.glob(FOLDER + '/*'):
        os.remove(f)


# 1.
first, cut = fresh(SAID), CUT[0]
again = walls(SAID)
check('1. the same walls and sites, no space cut again', again == first and CUT[0] == cut and first[0] and first[1], (len(first[0]), len(first[1]), CUT[0] - cut))
again[0][0]['span'][0] = 99.0
again[0].clear()
again[1].clear()
check('1. ...whatever is done to an answer', walls(SAID) == first)
check('1. ...and asked without the places, after and before', WC.walls(**SAID) == first[0] and not forget() and WC.walls(**SAID) == first[0] and walls(SAID) == first)


cut = CUT[0]
os.environ.pop(kicad_parser.PARSE_STORE)
check('1. ...and with no such folder, worked out each time', walls(SAID) == first and walls(SAID) == first and CUT[0] == cut + 4, CUT[0] - cut)
os.environ[kicad_parser.PARSE_STORE] = FOLDER


# 2.
def but(**new):
    """SAID with one of its things another: `ctx_...` one of the bench's"""
    s = copy.deepcopy(SAID)
    for k, v in new.items():
        (s['ctx'].__dict__ if k.startswith('ctx_') else s)[k.replace('ctx_', '')] = v(copy.deepcopy(s['ctx'].__dict__[k[4:]] if k.startswith('ctx_') else s[k]))
    return s


def put(o, k, v):
    o[k] = v
    return o


first_of = lambda key, v: lambda its: [NS(**{**its[0].__dict__, key: v}), *its[1:]]                                       # noqa: E731
OTHER = {
    'a piece of copper gone': but(ctx_fixed=lambda f: f[:1] + f[2:]), 'one on another layer': but(ctx_fixed=lambda f: [(*f[0][:4], frozenset({2}), f[0][5]), *f[1:]]),
    'an array\'s box': but(ctx_fixed=lambda f: [(*f[0][:5], 'src U1'), *f[1:]]), 'the window': but(ctx_win=lambda _w: (-1.0, 0.0, 21.0, 5.0)),
    'a hole': but(ctx_holes=lambda _h: []), 'the grid': but(ctx_cfg=lambda _c: NS(grid_step=0.2)), 'a pair': but(ctx_pairs=lambda _p: {}),
    'a lane\'s net': but(ctx_byname=lambda b: put(b, 'D0', (90, None))), 'where a lane begins': but(ctx_ends=lambda e: put(e, 'D0', ((0.0, 0.3), e['D0'][1]))),
    'its way out': but(ctx_tooth_dir=lambda d: put(d, 'D3', (0.0, 1.0))), 'its way in': but(ctx_stub_dir=lambda d: put(d, 'D1', (0.0, 1.0))),
    'a stub of the bus': but(ctx_base_segments=first_of('end_x', 1.0)), 'its width': but(ctx_base_segments=first_of('width', 0.1)),
    'a via': but(ctx_base_vias=first_of('y', 0.35)), 'its size': but(ctx_base_vias=first_of('size', 0.6)), 'its net': but(ctx_base_vias=first_of('net_id', 1)),
    'the lanes\' order': but(Fr=lambda _f: NS(M=LANES[::-1])), 'a layer\'s name': but(LNAME=lambda _n: ['F.Cu', 'In1.Cu', 'In2.Cu', 'Bottom']), 'a lane\'s line': but(refs=lambda r: put(r, 'D2', line(6))),
    'where its route begins': but(entry=lambda e: put(e, 'D3', 0.5)), 'where it ends': but(end=lambda e: put(e, 'D3', 19.5)), 'the ends asked': but(ends=lambda e: [q for q in e if q != ('D3', 0)]),
    'the track': but(trk=lambda _v: 0.2), 'the clearance': but(clr=lambda _v: 0.2), 'the via': but(via=lambda _v: 0.6), 'the pitch': but(pitch=lambda _v: 0.6), 'the band': but(band=lambda _v: 0.5)}
bad, told = [], []
for what, said in OTHER.items():
    want = fresh(said)
    fresh(SAID)
    if walls(said) != want:
        bad.append(what)
    if want != first:
        told.append(what)
check(f'2. {len(OTHER)} things changed, each by itself: as by a process that never saw the first', not bad, bad)
check('2. ...and each of them tells in the walls or the places', told == list(OTHER), sorted(set(OTHER) - set(told)))
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
