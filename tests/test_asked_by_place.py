#!/usr/bin/env python3
"""Two questions that were asked of every pair and are asked by place, with the same answers.

1. In which ball of an array a track's end lies (bga_fanout.geometry.PadsNear): of chance balls, round, square and turned, and
   chance ends, on a ball's edge too, those that endpoint_on_pad names among the ones handed over are those it names among all,
   in the same order; and few are handed over.
2. Which piece of a net's copper a pad is on first (connectivity._first_groups): of chance nets with pads on one layer or
   through the board, pieces of tracks of several widths on four layers, and vias in some pads, the piece is the one that
   _pad_touches_copper_group names asked of every piece in turn, and None where it names none.

  python3 tests/test_asked_by_place.py
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from bga_fanout.geometry import PadsNear, endpoint_on_pad               # noqa: E402
from connectivity import _first_groups, _pad_touches_copper_group       # noqa: E402
from kicad_parser import Pad, Segment, Via                              # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def pad(x, y, w, h, shape='rect', layers=('F.Cu',), drill=0.0, turned=0.0):
    return Pad(pad_number='1', net_id=1, net_name='N', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=w, size_y=h, shape=shape, layers=list(layers),
               drill=drill, pad_type='thru_hole' if drill else 'smd', component_ref='U1', rect_rotation=turned)


def balls():
    rnd, wrong, offered, whole, hits = random.Random(3), 0, 0, 0, 0
    for _ in range(60):
        pads = [pad(rnd.uniform(0, 12), rnd.uniform(0, 12), *(rnd.choice((.3, .45, .8)),) * 2 if rnd.random() < .6 else (.3, 1.1), shape=rnd.choice(('circle', 'rect')),
                    turned=rnd.choice((0.0, 0.0, 30.0))) for _k in range(rnd.randint(1, 90))]
        near = PadsNear(pads, .05)
        for _k in range(40):
            p = rnd.choice(pads)
            a = (p.global_x + rnd.choice((0, .15, p.size_x / 2, -p.size_x / 2, rnd.uniform(-2, 2))), p.global_y + rnd.choice((0, p.size_y / 2, rnd.uniform(-2, 2))))
            b = rnd.uniform(-1, 13), rnd.uniform(-1, 13)
            on = lambda its: [id(q) for q in its if endpoint_on_pad(q, *a, .05) or endpoint_on_pad(q, *b, .05)]                 # noqa: E731, B023
            got = near.at(a, b)
            wrong += on(got) != on(pads)
            offered, whole, hits = offered + len(got), whole + len(pads), hits + len(on(pads))
    check('1. the balls a track ends in, in their order', not wrong and hits > 500, (wrong, hits))
    check('1. ...of few that are handed over', offered < whole / 4, (offered, whole))


def pieces():
    rnd, wrong, on, none, L = random.Random(8), 0, 0, 0, ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    for _ in range(150):
        def track():
            x, y = rnd.uniform(0, 20), rnd.uniform(0, 20)
            return Segment(start_x=x, start_y=y, end_x=x + rnd.choice((0, rnd.uniform(-3, 3))), end_y=y + rnd.choice((0, rnd.uniform(-3, 3))), width=rnd.choice((.1, .2, .5)), layer=rnd.choice(L), net_id=1)
        groups = [[track() for _k in range(rnd.randint(1, 14))] for _g in range(rnd.randint(1, 7))]
        pads = []
        for _k in range(rnd.randint(1, 30)):
            s = rnd.choice(rnd.choice(groups))
            x, y = (rnd.choice((s.start_x, s.end_x)), s.start_y) if rnd.random() < .4 else (rnd.uniform(0, 20), rnd.uniform(0, 20))
            through = rnd.random() < .3
            pads.append(pad(x + rnd.choice((0, .2, -.35)), y, rnd.choice((.3, .6, 1.5)), rnd.choice((.3, .6)), layers=('*.Cu',) if through else (rnd.choice((L[0], L[3])),), drill=.25 if through else 0.0,
                            turned=rnd.choice((0.0, 45.0))))
        vias = [Via(x=p.global_x + rnd.choice((0, .1, .9)), y=p.global_y, size=.4, drill=.2, layers=['F.Cu', 'B.Cu'], net_id=1) for p in pads if rnd.random() < .3]
        want = [next((k for k, g in enumerate(groups) if _pad_touches_copper_group(p, g, vias, L)), None) for p in pads]
        got = _first_groups(pads, groups, vias, L)
        wrong, on, none = wrong + (got != want), on + sum(w is not None for w in want), none + want.count(None)
    check('2. the piece of copper each pad is on first', not wrong and on > 300 and none > 300, (wrong, on, none))
    check('2. ...no copper: on none', _first_groups(pads[:2], [], [], L) == [None] * len(pads[:2]))


balls()
pieces()
print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
