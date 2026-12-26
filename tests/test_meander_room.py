#!/usr/bin/env python3
"""meander_room.py: the meander that fits beside a straight piece of a track.

  python3 tests/test_meander_room.py

On random ground, 400 pieces of 0.5 to 15 mm with walls, gaps and open stretches to either side, single tracks and pairs' widths:
1. the bumps found stand in the room, all corners included, and the line drawn is longer by just what is said;
2. every piece of it runs at 0, 45 or 90 degrees, and no two arms stand nearer than they may;
3. no meander put together at random in the same room gains more;
4. asked for less than all, what is drawn gives it, with fewer bumps, and no more than one bump's corners too much;
5. two tracks drawn from one meander keep their distance all along, begin and end beside the piece, and get longer by the same.
On a small board, beside a piece of a net's track:
6. another net's track, pad and via, a hole and the board's edge leave the room the clearances say, to 3 micrometres; a pad with
   a clearance of its own keeps the larger; a net's own via is kept off by the gap it is given;
7. a track that goes gives its ground back, one that comes takes it.
"""
import contextlib
import io
import math
import os
import random
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import meander_room as M                                                 # noqa: E402

N, BAD = [0], []


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def ground(rnd):
    """(its length, the places, room to the left, to the right)"""
    length = rnd.uniform(0.5, 15)
    t = np.linspace(0, length, max(2, round(length / M.STEP) + 1))
    sides = []
    for _ in range(2):
        v = np.full(len(t), 1.0)
        for _wall in range(rnd.randint(0, 6)):
            i = rnd.randrange(len(t))
            v[i:i + rnd.randint(4, max(5, len(t) // 3))] = rnd.random() * rnd.choice((0, 1, 1))
        sides.append(v)
    return length, t, *sides


def longer(points, length):
    return sum(math.dist(p, q) for p, q in zip(points, points[1:])) - length


def fits(points, t, left, right):
    """whether every point of the line lies in the room: at each place no farther aside than the least of the samples round it"""
    for (x, y), (u, v) in zip(points, points[1:]):
        s = np.linspace(0, 1, 30)
        px, py = x + (u - x) * s, y + (v - y) * s
        if (py > np.interp(px, t, left) + 1e-6).any() or (-py > np.interp(px, t, right) + 1e-6).any():
            return False
    return True


def by_chance(rnd, t, left, right, half, cut):
    """the length a meander put together at random gains, 0 where none came about"""
    h, n, m = M._on_lattice(half, cut)
    at, its = rnd.uniform(m * h, 1.0), []
    k = round(at / h)
    while (k + 2 * n + m) * h < t[-1]:
        q, r = (-its[-1][1] if its and rnd.random() < 0.8 else rnd.choice((1, -1))), rnd.random() * 1.0
        its.append((k * h, q, r))
        if not M.follows(its[-2], its[-1], half) if len(its) > 1 else False:
            its.pop()
            break
        k += 2 * n
    while its:
        if its[0][2] >= 2 * m * h and its[-1][2] >= 2 * m * h and all(a[2] + b[2] >= 2 * m * h for a, b in zip(its, its[1:])) \
                and fits(M.line_of((0, 0), (t[-1], 0), its, half, cut), t, left, right):
            return M.gained(its, half, cut)
        its.pop()
    return 0.0


def random_ground():
    rnd, wrong = random.Random(7), {k: 0 for k in range(1, 6)}
    drawn = tried = 0
    for _ in range(400):
        length, t, left, right = ground(rnd)
        half, cut = rnd.choice(((0.1, 0.05), (0.15, 0.075), (0.22, 0.11), (0.31, 0.12)))
        mm, its = M.bumps(t, left, right, half, cut)
        for _k in range(8):
            other = by_chance(rnd, t, left, right, half, cut)
            tried += other > 0
            wrong[3] += other > mm + 0.15           # (the walls' last sample is read as the lower, by chance as it is)
        if not its:
            continue
        drawn += 1
        line = M.line_of((0, 0), (length, 0), its, half, cut)
        wrong[1] += not fits(line, t, left, right) or abs(longer(line, length) - mm) > 1e-9 or abs(M.gained(its, half, cut) - mm) > 1e-9
        angles = [math.degrees(math.atan2(v - y, u - x)) % 45 for (x, y), (u, v) in zip(line, line[1:])]
        arms = sorted(x for (x, y), (u, v) in zip(line, line[1:]) if abs(x - u) < 1e-9)
        wrong[2] += any(min(a, 45 - a) > 1e-6 for a in angles) or any(b - a < 2 * half - 1e-9 for a, b in zip(arms, arms[1:]) if b - a > 1e-9)
        need = rnd.random() * mm
        some, part = M.just(its, need, half, cut)
        wrong[4] += some < need - 1e-9 or len(part) > len(its) or some > need + 4 * cut \
            or abs(longer(M.line_of((0, 0), (length, 0), part, half, cut), length) - some) > 1e-9
        # (two tracks need a little of the piece before the first bump and after the last)
        apart = half * 0.9
        rim = (t < 0.21 * apart) | (t > length - 0.21 * apart)
        its = M.bumps(t, np.where(rim, 0, left), np.where(rim, 0, right), half, cut)[1]
        if not its:
            continue
        line = M.line_of((0, 0), (length, 0), its, half, cut)
        one, two = (M.beside_line(line, off) for off in (apart / 2, -apart / 2))
        ways = lambda p: [(b[0] - a[0], b[1] - a[1]) for a, b in zip(p, p[1:])]                              # noqa: E731
        off = [abs(u * (c[1] - a[1]) - v * (c[0] - a[0])) / math.hypot(u, v) for a, c, (u, v) in zip(one, two, ways(line))]
        level = max(abs(p[1] - s * apart / 2) for line_, s in ((one, 1), (two, -1)) for p in (line_[0], line_[-1]))
        wrong[5] += abs(longer(one, one[-1][0] - one[0][0]) - longer(two, two[-1][0] - two[0][0])) > 1e-6 \
            or max(abs(d - apart) for d in off) > 1e-9 or level > 1e-9
    check('1. every meander stands in its room and is as long as said', not wrong[1], f'{wrong[1]} of {drawn}')
    check('2. at 0, 45 and 90 degrees, its arms apart', not wrong[2], f'{wrong[2]} of {drawn}')
    check('3. none put together at random gains more', not wrong[3] and tried > 200, f'{wrong[3]} of {tried}')
    check('4. less asked for, less drawn', not wrong[4], f'{wrong[4]} of {drawn}')
    check('5. two tracks from one meander', not wrong[5], f'{wrong[5]} of {drawn}')
    check('...on ground that has room and ground that has none', 100 < drawn < 400, str(drawn))


def small_board():
    from kicad_parser import Segment, parse_kicad_pcb
    from routing_config import GridRouteConfig
    from synth import RoutingBoard
    b = RoutingBoard(w=60, h=40)
    b.pad('A1', 2, 20, 'A')
    b.pad('A2', 58, 20, 'A')
    b.seg(2, 20, 58, 20, 'A', w=0.2)
    b.seg(8, 20.8, 12, 20.8, 'T', w=0.3)                                    # another net's track, below
    b.pad('P', 18, 21, 'P', sx=1.0, sy=0.8)                                 # its pad
    b.via(26, 19.2, 'V', size=0.6)                                          # its via, above
    b.via(34, 20.9, 'A', size=0.6)                                          # a via of its own, off the piece
    b.pad('O', 42, 21.2, 'O', sx=1.0, sy=0.8)                               # a pad with a clearance of its own
    text = b.text().replace('(net %d "O")' % b.net('O'), '(net %d "O") (clearance 0.5)' % b.net('O'), 2).replace(
        '  (net %d "O") (clearance 0.5)' % b.net('O'), '  (net %d "O")' % b.net('O'), 1)
    text = text.replace('  (gr_rect', '  (footprint "synth:H" (layer "F.Cu") (uuid "h") (at 50 19)\n    (property "Reference" "H" (at 0 0 0) (layer "F.SilkS")'
                        ' (uuid "hr"))\n    (pad "" np_thru_hole circle (at 0 0) (size 0.8 0.8) (drill 0.8) (layers "*.Cu" "*.Mask") (uuid "hp"))\n  )\n  (gr_rect', 1)
    with tempfile.TemporaryDirectory(prefix='meander_room_') as td, contextlib.redirect_stdout(io.StringIO()):
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
        pcb = parse_kicad_pcb(path)
    config = GridRouteConfig(clearance=0.15, layers=['F.Cu', 'B.Cu'], board_edge_clearance=0.3)
    room = M.Room(pcb, config)
    net = next(i for i, n in pcb.nets.items() if n.name == 'A')
    own = {id(s) for s in pcb.segments if s.net_id == net}

    def at(x, reach=3.0):
        t, left, right = room.beside('F.Cu', (2.0, 20.0), (58.0, 20.0), (net,), 0.1, reach, 0.2, own)
        k = int(np.argmin(abs(t - (x - 2.0))))
        return left[k], right[k]                                            # (to the left of a way to the right: down on the board)
    near = lambda got, want: abs(got - (want - M.SPARE)) < 0.003                                              # noqa: E731
    check("6. a track of another net: its edge, the clearance, half its own width", near(at(10)[0], 0.8 - 0.15 - 0.15 - 0.1), f'{at(10)}')
    check('6. ...and nothing on its other side', at(10)[1] == 3.0, f'{at(10)}')
    check('6. a pad', near(at(18)[0], 1.0 - 0.4 - 0.15 - 0.1), f'{at(18)}')
    check('6. a via', near(at(26)[1], 0.8 - 0.3 - 0.15 - 0.1), f'{at(26)}')
    check('6. a via of its own: the gap asked for', near(at(34)[0], 0.9 - 0.3 - 0.2 - 0.1), f'{at(34)}')
    check('6. a pad with a clearance of its own', near(at(42)[0], 1.2 - 0.4 - 0.5 - 0.1), f'{at(42)}')
    from obstacle_map import resolve_hole_clearance
    hole = max(0.15, 0.2, resolve_hole_clearance(pcb, config))
    check('6. a hole', near(at(50)[1], 1.0 - 0.4 - hole - 0.1), f'{at(50)}, {hole}')
    far = room.beside('F.Cu', (20.0, 1.0), (30.0, 1.0), (net,), 0.1, 3.0, 0.2)
    check("6. the board's edge", near(far[2][100], 1.0 - 0.3 - 0.1) and far[1][100] == 3.0, f'{far[2][100]} {far[1][100]}')
    gone = [s for s in pcb.segments if pcb.nets[s.net_id].name == 'T']
    pcb.segments = [s for s in pcb.segments if s not in gone]
    room.moved(gone)
    check('7. a track gone gives its ground back', at(10)[0] == 3.0, f'{at(10)}')
    come = Segment(8, 19.5, 12, 19.5, 0.2, 'F.Cu', gone[0].net_id)
    pcb.segments.append(come)
    room.moved([come])
    check('7. one that comes takes it', near(at(10)[1], 0.5 - 0.1 - 0.15 - 0.1), f'{at(10)}')


if __name__ == '__main__':
    random_ground()
    small_board()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
    sys.exit(1 if BAD else 0)
