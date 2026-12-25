#!/usr/bin/env python3
"""Which moved nets' copper stands near a pad's way out, asked of all the copper at once, is what the plain loops
found that held each pad against each piece (awx/route_bus.py: _nets_near, walls_made's).

  python3 tests/test_622_nets_near_at_once.py

The loops are kept here as the reference, on strewn copper from a fixed seed: tracks and vias of many nets, pads with
an escape of several pieces end on end, some a hair apart, and pads with none.

1. the plain loops' nets, each at the plain loops' distance to the last bit, in the plain loops' order -- which net is
   tried first hangs on it; two nets equally near among them;
2. no copper at all: no net;
3. the lanes' remedies ask it.
"""
import collections
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_placer')]
os.environ.pop('AWX_RULES', None)
try:
    import numpy  # noqa: F401
    import route_bus as rb
except ImportError as e:
    print(f'SKIP: {e}')
    sys.exit(77)

BAD = []
N = [0]


def check(what, got, want=True):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


class Piece:
    """a segment, a via or a pad, by its numbers alone"""

    def __init__(self, **k):
        self.__dict__.update(k)


def seg(x0, y0, x1, y1, net):
    return Piece(start_x=x0, start_y=y0, end_x=x1, end_y=y1, net_id=net)


def via(x, y, size, net):
    return Piece(x=x, y=y, size=size, net_id=net)


# ---- the plain loops, as they stood
def plain_near(segs, vias, copper):
    own = collections.defaultdict(list)
    for s in copper:
        own[s.net_id].append(s)

    def dist(q, s):
        ax, ay, dx, dy = s.start_x, s.start_y, s.end_x - s.start_x, s.end_y - s.start_y
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((q[0] - ax) * dx + (q[1] - ay) * dy) / L))
        return math.hypot(q[0] - ax - t * dx, q[1] - ay - t * dy)

    def way_out(p):
        pts, r0 = [(p.global_x, p.global_y)], max(p.size_x, p.size_y) / 2
        left = [s for s in own.get(p.net_id, ()) if p.net_id
                and max(abs(s.start_x - p.global_x), abs(s.start_y - p.global_y),
                        abs(s.end_x - p.global_x), abs(s.end_y - p.global_y)) < rb.CAGE_VIEW]
        grew = True
        while grew and left:
            grew = False
            for s in list(left):
                ends = ((s.start_x, s.start_y), (s.end_x, s.end_y))
                if any(math.hypot(q[0] - e[0], q[1] - e[1]) <= (r0 if i == 0 else 1e-3)
                       for i, q in enumerate(pts) for e in ends):
                    pts += ends
                    left.remove(s)
                    grew = True
        return pts

    def near(p):
        d = {}
        for q in way_out(p):
            for s in segs:
                if abs(s.start_x - q[0]) < rb.WALL_NEAR + abs(s.end_x - s.start_x) and \
                        abs(s.start_y - q[1]) < rb.WALL_NEAR + abs(s.end_y - s.start_y):
                    x = dist(q, s)
                    if x < rb.WALL_NEAR and x < d.get(s.net_id, 9e9):
                        d[s.net_id] = x
            for v in vias:
                x = math.hypot(v.x - q[0], v.y - q[1])
                if x < rb.WALL_NEAR and x < d.get(v.net_id, 9e9):
                    d[v.net_id] = x
        return {k: x for k, x in d.items() if k != p.net_id}
    return near


rnd = random.Random(622)
HAIRS = (0.0, 0.0, 0.0009, 0.0021, 0.01)        # (within the thousandth that joins, and past it)


def run_on(x, y, net, n):
    """a track of n pieces from (x, y) on, each beginning a hair from where the last ended, a via at some of the turns"""
    segs, vias = [], []
    for _ in range(n):
        a, k = rnd.choice(range(8)) * math.pi / 4, rnd.uniform(0.05, 1.2)
        x1, y1 = x + k * math.cos(a), y + k * math.sin(a)
        e = [(x, y), (x1, y1)]
        rnd.shuffle(e)
        segs.append(seg(*e[0], *e[1], net))
        if rnd.random() < 0.3:
            vias.append(via(x1 + rnd.choice(HAIRS), y1, rnd.choice((0.25, 0.45)), net))
            x1 += rnd.choice((0.0, 0.1, 0.2, 0.3))      # (the next piece begins somewhere on the via, or just past it)
        x, y = x1 + rnd.choice(HAIRS), y1
    return segs, vias


def pad(x, y, net):
    return Piece(global_x=x, global_y=y, size_x=rnd.uniform(0.2, 0.5), size_y=rnd.uniform(0.2, 0.5), net_id=net)


# 1. thirty pads of a dozen nets in a field of moved copper; some of the copper their own escapes
wrong = asked = seen = ties = 0
for _ in range(25):
    pads = [pad(rnd.uniform(0, 12), rnd.uniform(0, 12), rnd.randint(0, 12)) for _p in range(30)]
    own, moved_s, moved_v = [], [], []
    for p in pads:
        if rnd.random() < 0.6:
            own += run_on(p.global_x + rnd.choice((0.0, 0.1, 0.4)), p.global_y, p.net_id, rnd.randint(1, 5))[0]
    for net in rnd.sample(range(1, 40), 12):
        s_, v_ = run_on(rnd.uniform(0, 12), rnd.uniform(0, 12), net, rnd.randint(1, 12))
        moved_s, moved_v = moved_s + s_, moved_v + v_
    # (two nets' copper alike far from a pad: which comes first is the order they were met in)
    twin = moved_s[0]
    moved_s.append(seg(twin.start_x, twin.start_y, twin.end_x, twin.end_y, 99))
    a, b = rb._nets_near(moved_s, moved_v, own + moved_s), plain_near(moved_s, moved_v, own + moved_s)
    for p in pads:
        x, y = list(a(p).items()), list(b(p).items())
        wrong += x != y
        asked += 1
        seen += len(y)
        ties += len({d for _n, d in y}) < len(y)
check('1. the nets near a pad, how near, and their order: the plain loops\'', wrong, 0)
check('1. ...pads asked, nets found, some equally near', asked == 750 and seen > 900 and ties > 20)
none = rb._nets_near([], [], [])(pad(1.0, 1.0, 3))
check('2. no copper at all: no net', none, {})

SRC = open(os.path.join(ROOT, 'awx', 'route_bus.py'), encoding='utf-8').read()
check('3. the remedies ask it', '= _nets_near(segs, vias, b_out.segments)' in SRC)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
