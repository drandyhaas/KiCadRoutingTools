#!/usr/bin/env python3
"""A track drawn off a via keeps the via's bar along its PIECES, not at its points alone (awx/lattice_ends.py: via_off,
drawn_off_by).

  python3 tests/test_622_lattice_via_off_piece.py

On the half-pitch lattice a track's point a step beside a via is drawn off it. Its next point, a step along the track,
may be drawn off a via on its other side: the piece between the two then leans toward each via, and its nearest place
to one is inside the piece, nearer than either point. Drawn off for the point alone, such a piece stood inside the
via's bar by more than the hair the point was given (a half pitch of 0.375 mm beside a via of 0.5: the points 0.402
from the via's centre, the piece 0.3979, the bar 0.4 -- a track 2 um into a via's clearance).

Over half pitches from 0.25 to 0.5 mm, vias from 0.25 to 0.5 mm and tracks from 0.09 to 0.15 mm, a point `h` beside a
via on one side and the next point, `along` on, beside a via on the other, each drawn off its via by what via_off
gives -- both by the pads' layer's offset, both by another layer's, or one by each (a point of another layer takes
the pads' layer's offset where the wider would draw it into a pad):

1. where the step alone keeps the bar and the hair, nothing is drawn off;
2. the point keeps its bar and the hair: the fan-out's on the pads' layer, the lanes' audit's on another;
3. the piece keeps the fan-out's bar from both vias, drawn either way on either layer -- wherever two such vias leave
   a track any way between them;
4. ...and one drawn by each offset does, wherever some offset of the pads' layer's point lets it;
5. a point whose own offset already leaves every such piece its bar is drawn off no further.
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import lattice_ends as FL  # noqa: E402

BAD, NCHK = [], [0]
HAIR = 0.002
EPS = 1e-9


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def seg_dist(q, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / (vx * vx + vy * vy)))
    return math.hypot(q[0] - a[0] - t * vx, q[1] - a[1] - t * vy)


def offsets(rules, h, along):
    """via_off's two offsets for a step `h` across and `along` the track -- as this code takes them"""
    try:
        return FL.via_off(rules, h, along)
    except TypeError:
        return FL.via_off(rules, h)         # (the point's own offset: no step along the track asked)


def piece(h, along, da, db):
    """the least distance to either via's centre of the piece between a point drawn `da` off a via a step `h` on its
    one side and the next point, `along` on, drawn `db` off a via a step `h` on its other side"""
    p1, p2 = (-da, 0.0), (db, along)
    return min(seg_dist((h, 0.0), p1, p2), seg_dist((-h, along), p1, p2))


worst = {k_: (0.0, None) for k_ in ('idle', 'point', 'wide', 'pads', 'other', 'mixed', 'more')}
n_off = n_way = n_mixed = n_same = 0


def note(key, short, what):
    if short > worst[key][0]:
        worst[key] = (short, what)


for via in (0.25, 0.3, 0.33, 0.45, 0.5):
    for track in (0.09, 0.1, 0.15):
        for hx in (0.25, 0.325, 0.375, 0.4, 0.5):
            for hy in (0.25, 0.325, 0.375, 0.4, 0.5):
                rules = {'clearance': 0.1, 'track': track, 'via_size': via, 'via_drill': via - 0.2, 'fan_track': track,
                         'grid': 0.025}
                fan = via / 2 + 0.1 + track / 2
                wide = max(fan, via / 2 + 0.1 + 0.005 + track / 2 + 0.025 / 2)
                p, o = (max(v_, 0.0) for v_ in offsets(rules, hx, hy))
                p0, o0 = max(fan + HAIR - hx, 0.0), max(wide + HAIR - hx, 0.0)
                case = f'via {via} track {track} half pitch {hx} x {hy}'
                if hx >= fan + HAIR:
                    note('idle', p, f'{case}: drawn off {p:.4f} on the pads\' layer')
                if hx >= wide + HAIR:
                    note('idle', o, f'{case}: drawn off {o:.4f} on another layer')
                note('point', fan + HAIR - (hx + p), f'{case}: the point {hx + p:.4f} from its via, its bar {fan:.4f} and the hair')
                note('wide', wide + HAIR - (hx + o), f'{case}: the point {hx + o:.4f} from its via, the audit\'s bar {wide:.4f} and the hair')
                if o0 <= 0:
                    continue
                n_off += 1
                # (two vias a step either side of a track, a step along it apart: no track passes between them where
                # their centres stand nearer than two bars)
                if math.hypot(2 * hx, hy) / 2 < fan + EPS:
                    continue
                n_way += 1
                note('pads', fan - piece(hx, hy, p, p), f'{case}: the piece {piece(hx, hy, p, p):.4f} from a via, its bar {fan:.4f}')
                note('other', fan - piece(hx, hy, o, o), f'{case}: the piece {piece(hx, hy, o, o):.4f} from a via, its bar {fan:.4f}')
                # (one point by each offset: some offset of the pads' layer's point, its own or more, clears both vias?)
                top = hy * hy / (4 * hx)
                if piece(hx, hy, o, o) >= fan - EPS and any(piece(hx, hy, p0 + (top - p0) * i_ / 400, o) >= fan
                                                            for i_ in range(401) if top > p0):
                    n_mixed += 1
                    note('mixed', fan - piece(hx, hy, p, o), f'{case}: the piece {piece(hx, hy, p, o):.4f} from a via, its bar {fan:.4f}')
                if piece(hx, hy, p0, p0) >= fan and piece(hx, hy, o0, o0) >= fan and piece(hx, hy, p0, o0) >= fan:
                    n_same += 1
                    note('more', max(p - p0, o - o0), f'{case}: drawn off {p:.5f} / {o:.5f}, its points\' own offsets '
                                                      f'{p0:.5f} / {o0:.5f}')

check(f'(the cases) {n_off} with a point drawn off, {n_way} of them with a way between two such vias, {n_mixed} where one '
      f'point by each offset has one, {n_same} whose points\' own offsets leave every piece its bar',
      n_off >= 100 and n_way >= 60 and n_mixed >= 40 and n_same >= 20, (n_off, n_way, n_mixed, n_same))
check('1. where the step alone keeps the bar and the hair, nothing is drawn off', worst['idle'][0] <= EPS, worst['idle'][1])
check('2. on the pads\' layer the point keeps the fan-out\'s bar and the hair', worst['point'][0] <= EPS, worst['point'][1])
check('2. on another layer the point keeps the lanes\' audit\'s bar and the hair', worst['wide'][0] <= EPS, worst['wide'][1])
check('3. on the pads\' layer the piece between two points drawn off opposite ways keeps the bar from both vias',
      worst['pads'][0] <= EPS, worst['pads'][1])
check('3. ...and on another layer', worst['other'][0] <= EPS, worst['other'][1])
check('4. ...and a piece with one point drawn by each offset', worst['mixed'][0] <= EPS, worst['mixed'][1])
check('5. a point whose own offset leaves every such piece its bar is drawn off no further', worst['more'][0] <= EPS,
      worst['more'][1])

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
if BAD:
    print(f'FAILED: {len(BAD)}')
    sys.exit(1)
