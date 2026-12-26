#!/usr/bin/env python3
"""Which of a net's pieces are joined to a pad, each point come to asked once, is what the plain loop found that asked
every piece left again of every point found so far (awx/route_bus.py: _copper_joined, _shut_on_grid's).

  python3 tests/test_622_copper_joined_once.py

The loop is kept here as the reference, on strewn copper from a fixed seed: tracks and vias of one net, some end on
end, some a hair apart, within the thousandth of a millimetre that joins and past it.

1. the pieces the loop found, some of the net joined and some left apart;
2. no copper: nothing joined;
3. a run of thousands of pieces end on end is joined whole in a moment;
4. the grade asks it.
"""
import math
import os
import random
import sys
import time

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


# ---- the plain loop, as it stood
def plain_joined(segs, vias, x, y, r):
    left, vs, at, out = list(segs), list(vias), [(x, y, r)], []
    grew = True
    while grew:
        grew = False
        for s in list(left):
            ends = ((s.start_x, s.start_y), (s.end_x, s.end_y))
            if any(math.hypot(e[0] - q[0], e[1] - q[1]) <= q[2] + 1e-3 for e in ends for q in at):
                left.remove(s)
                out.append(s)
                grew = True
                at += [(e[0], e[1], 1e-3) for e in ends]
        for v in list(vs):
            if any(math.hypot(v.x - q[0], v.y - q[1]) <= q[2] + 1e-3 for q in at):
                vs.remove(v)
                out.append(v)
                grew = True
                at.append((v.x, v.y, v.size / 2.0))
    return out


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


# 1. a net's copper: several tracks, some joined, some a hair short of it
wrong = joined = apart = 0
for _ in range(60):
    segs, vias = [], []
    for _t in range(rnd.randint(0, 7)):
        x, y = (rnd.uniform(0, 5), rnd.uniform(0, 5))
        if segs and rnd.random() < 0.6:
            s = rnd.choice(segs)
            x, y = s.end_x + rnd.choice(HAIRS), s.end_y
        s_, v_ = run_on(x, y, 1, rnd.randint(1, 8))
        segs, vias = segs + s_, vias + v_
    rnd.shuffle(segs)
    ask = rb._copper_joined(segs, vias)
    for _p in range(8):
        if segs and rnd.random() < 0.7:
            s = rnd.choice(segs)
            q = (s.start_x + rnd.uniform(-0.2, 0.2), s.start_y, rnd.uniform(0.1, 0.25))
        else:
            q = (rnd.uniform(0, 5), rnd.uniform(0, 5), rnd.uniform(0.1, 0.25))
        x, y = {id(o) for o in ask(*q)}, {id(o) for o in plain_joined(segs, vias, *q)}
        wrong += x != y
        joined += len(y)
        apart += bool(y) and len(y) < len(segs) + len(vias)
check('1. the pieces joined to a pad: the plain loop\'s', wrong, 0)
check('1. ...some joined, some of the net left apart', joined > 1000 and apart > 100)
check('2. no copper: nothing joined', rb._copper_joined([], [])(0.0, 0.0, 0.2), [])

# 3. a net of 6000 pieces in one long run, asked from its end: every point once
line = [seg(i * 0.1, 0.0, (i + 1) * 0.1, 0.0, 1) for i in range(6000)]
rnd.shuffle(line)
t = time.process_time()
got = rb._copper_joined(line, [])(0.0, 0.0, 0.1)
t = time.process_time() - t
check('3. a run of 6000 pieces is joined whole', len(got), 6000)
check(f'3. ...in {t:.2f} s of processor', t < 5.0)

SRC = open(os.path.join(ROOT, 'awx', 'route_bus.py'), encoding='utf-8').read()
check('4. the grade asks it', '= _copper_joined([' in SRC)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
