"""past_tracks: the line a lane is planned along goes past the tracks of the other buses. An array to the east, a part in front of it to the west with another bus's tracks between
the two on one layer, and behind that part a row this bus goes to: every chord to the row lies across those tracks.

1. a line that lies across another bus's track on its lane's own layer is drawn anew, past the outside of them all, across none, clear of everything that stands and no longer
   than its chord and two vias; the others keep theirs: across none of them, on another layer, with its ends on two layers, across a track that is no other bus's;
2. where several go through passages that hold one each, each takes one of its own; where one passage holds them all it is open board to them; one that holds two is taken by two,
   the first of them in its middle or not, and one that two would fill to the last hundredth by one;
3. no way: a lane shut in at its tooth keeps its line, and so does one whose way round is longer than two vias are worth;
4. a pair goes through no gap that only holds a single;
5. what is asked again is remembered: the same lines and no room measured; where a track of theirs, a pad or an end stands elsewhere it is worked out anew."""
import math
import os
import sys
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import braid as bd  # noqa: E402
import past_tracks as PT  # noqa: E402
import round_room  # noqa: E402
import rules  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


NS = types.SimpleNamespace
PITCH = bd.LANE_MIN


def pad(x, y, w=0.5, h=0.5, layers=('F.Cu',), net=0, number='1'):
    return NS(global_x=x, global_y=y, size_x=w, size_y=h, layers=list(layers), drill=0.0, pad_type='smd', shape='rect', rect_rotation=0.0, roundrect_rratio=0.0, local_clearance=0.0,
              net_id=net, net_name='', pad_number=number, component_ref='')


def track(a, b, layer='F.Cu', net=90, uuid='joint-other-0'):
    return NS(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=bd.TRACK, layer=layer, net_id=net, uuid=uuid)


# the source array: pads from (50, 0) to (60, 10), its lanes' teeth on its south edge (y down: 11); the part in front of it: pads about (30, 5); the row behind: x = 10
SRC = [pad(50.0 + i, 0.0 + j, 0.4, 0.4) for i in range(11) for j in range(11)]
FRONT = [pad(30.0, 0.5 * j, 0.8, 0.3) for j in range(21)]
# another bus's tracks, from balls of the array to that part, one beside the other and well south of the straight line
THEIRS = [track(a, b) for k in range(3) for a, b in (((51.0 + k, 10.0), (51.0 + k, 11.0)), ((51.0 + k, 11.0), (49.0 + k, 13.0 + 0.5 * k)), ((49.0 + k, 13.0 + 0.5 * k), (33.0, 13.0 + 0.5 * k)),
                                                     ((33.0, 13.0 + 0.5 * k), (30.5, 6.0 + k)))]


def lanes(ends, segments=THEIRS, more=(), layer='F.Cu', pairs=(), berth=None, paths=None):
    """past_tracks.lines of lanes {name: (tooth, berth)}; (its lines, the context)"""
    names = list(ends)
    pcb = NS(footprints={'S': NS(pads=SRC), 'P': NS(pads=FRONT), 'M': NS(pads=list(more))}, segments=list(segments), vias=[], zones=[], keepouts=[], nets={}, source_path=None,
             board_info=NS(board_outline=[(-10, -20), (80, -20), (80, 60), (-10, 60)], board_bounds=(-10, -20, 80, 60), board_cutouts=[]))
    prs = {n: (n + '_P', n + '_N') for n in pairs}
    legs = [g for n in names for g in prs.get(n, (n,))]
    ctx = NS(pcb=pcb, ends={n: (*e, 'R') for n, e in ends.items()}, paths={n: [tuple(e[0]), tuple(e[1])] for n, e in ends.items()} | dict(paths or {}), pairs=prs, src_ref={n: 'S' for n in names},
             tooth_layer={n: layer for n in names}, tooth_dir={n: (0.0, 1.0) for n in names}, dest_layer={n: berth or layer for n in names}, byname={g: (i + 1, None) for i, g in enumerate(legs)}, cfg=NS(grid_step=0.05))
    return PT.lines(ctx), ctx


def clear(ctx, line, wide=0.0, but=0.3):
    """the least a lane's middle on `line` has over what it needs, off its ends"""
    p = np.array(line, float)
    p = p[(np.hypot(*(p - p[0]).T) > but) & (np.hypot(*(p - p[-1]).T) > but)]
    B = round_room.Beside(ctx.pcb, ['F.Cu'], bd.TRACK, bd.CLEAR, 0.05, bd.LANE_MIN)
    return float(B.spare(p)[0].min()) - wide


def meets(line, segments=THEIRS, layer='F.Cu'):
    import shapely
    q = shapely.LineString(line)
    return [s for s in segments if s.layer == layer and q.intersects(shapely.LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]))]


long = lambda p: sum(math.dist(a, b) for a, b in zip(p, p[1:]))          # noqa: E731
gate = lambda p, y=14.0: next((a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) for a, b in zip(p, p[1:]) if a[1] < y <= b[1]), math.inf)          # noqa: E731  (where it first goes south over y)

# ---- 1
E = {'a': ((55.0, 11.0), (10.0, 4.0)), 'b': ((57.0, 11.0), (10.0, 6.0))}
got, ctx = lanes(E)
check('1. a line that lies across another bus\'s tracks is drawn anew', set(got) == {'a', 'b'} and all(meets(ctx.paths[n]) for n in E), got.keys())
check('1. ...across none, from tooth to berth', all(not meets(got[n]) and got[n][0] == E[n][0] and got[n][-1] == E[n][1] for n in got))
check('1. ...past the outside of them all', all(max(y for x, y in got[n] if 33 <= x <= 49) > 14.0 for n in got), {n: max(y for _x, y in got[n]) for n in got})
check('1. ...clear of all that stands', all(clear(ctx, got[n]) > -0.02 for n in got), {n: clear(ctx, got[n]) for n in got})
check('1. ...no longer than its chord and two vias', all(math.dist(*E[n]) < long(got[n]) < math.dist(*E[n]) + 2 * rules.VIA_MM for n in got), {n: long(got[n]) for n in got})
check('1. ...nobody\'s on another layer', not lanes(E, layer='B.Cu')[0])
check('1. ...nor whose ends stand on two', not lanes(E, berth='B.Cu')[0])
check('1. ...nor across a track of no other bus', not lanes(E, segments=[track((s.start_x, s.start_y), (s.end_x, s.end_y), uuid='7e1f') for s in THEIRS])[0])
check('1. ...nor a line that is past them already', set(lanes(E, paths={'a': got['a']})[0]) == {'b'})

# ---- 2: a wall of pads south of the teeth (y = 14), a gap for one lane every 2 mm
ONE = bd.TRACK + 2 * bd.CLEAR + 0.12
WALL = [pad(50.0 + 2.0 * i, 14.0, 2.0 - ONE, 0.6) for i in range(9)] + [pad(48.8, 12.9, 0.4, 3.0), pad(67.2, 12.3, 0.4, 4.0)]
SOUTH = [track((50.0, 10.0), (50.0, 11.0)), track((50.0, 11.0), (33.0, 13.0)), track((33.0, 13.0), (30.5, 6.0))]
E2 = {n: ((x, 11.0), (10.0, 5.0 + 0.5 * i)) for i, (n, x) in enumerate((('a', 53.0), ('b', 55.0), ('c', 57.0)))}
got, ctx = lanes(E2, SOUTH, WALL)
at = {n: round(gate(got[n]), 1) for n in got}
check('2. three through gaps that hold one lane each: each by a gap of its own', len(at) == 3 and min(abs(a - b) for i, a in enumerate(at.values()) for b in list(at.values())[i + 1:]) > 1.5, at)
check('2. ...clear of all that stands', all(clear(ctx, got[n]) > -0.02 for n in got), {n: clear(ctx, got[n]) for n in got})
WIDE = [pad(52.0, 14.0, 6.0, 0.6), pad(63.0, 14.0, 6.0, 0.6)] + WALL[-2:]
got, ctx = lanes(E2, SOUTH, WIDE)
check('2. a gap that holds them all: all through it, no way longer than it need be', len(got) == 3 and all(55 < gate(got[n]) < 60 for n in got), got.keys())



def wall(*gaps):
    """pads south of the teeth with a gap at each x, `wide` mm wider than what one lane needs"""
    xs = [48.8, *(v for x, w in gaps for v in (x - (ONE - 0.12 + w) / 2, x + (ONE - 0.12 + w) / 2)), 67.2]
    return [pad((a + b) / 2, 14.0, b - a, 0.6) for a, b in zip(xs[::2], xs[1::2])] + WALL[-2:]


for more, want in ((0.2, (2, 1, 0)), (0.01, (1, 1, 1))):
    got, ctx = lanes(E2, SOUTH, wall((51.5, PITCH + more), (54.0, 0.2), (56.5, 0.2)))
    at = [round(float(gate(p)), 1) for p in got.values()]
    n_ = tuple(sum(abs(x - g) < 1 for x in at) for g in (51.5, 54.0, 56.5))
    check(f'2. three lanes, a gap a pitch and {more:g} mm wider than for one and two gaps for one: {want} through them', n_ == want, (n_, at))

# ---- 3
got, _c = lanes({'a': ((55.0, 11.0), (10.0, 4.0))}, THEIRS + [track((54.0, 10.0), (54.0, 11.5)), track((54.0, 11.5), (56.0, 11.5)), track((56.0, 11.5), (56.0, 10.0))])
check('3. shut in by a track of theirs: it keeps its line', not got, got.keys())
FAR = [track((51.0, 10.0), (49.0, 30.0)), track((49.0, 30.0), (30.5, 9.0))]
check('3. so does one whose way round is longer than two vias are worth', not lanes({'a': ((55.0, 11.0), (10.0, 4.0))}, FAR)[0])

# ---- 4
got, ctx = lanes({'a': ((55.0, 11.0), (10.0, 4.0))}, SOUTH, WALL)
check('4. a single goes through a gap that holds one', 'a' in got and not meets(got['a'], SOUTH))
check('4. ...a pair does not', not lanes({'a': ((55.0, 11.0), (10.0, 4.0))}, SOUTH, WALL, pairs=('a',))[0])
got, ctx = lanes({'a': ((55.0, 11.0), (10.0, 4.0))}, SOUTH, WIDE, pairs=('a',))
check('4. ...but one it has room in', 'a' in got and clear(ctx, got['a'], PT._pairs.pitch(bd.TRACK) / 2) > -0.02)

# ---- 5
measured, plain = [], PT.Cells.measure
PT.Cells.measure = lambda self: (measured.append(1), plain(self))[1]
PT.DRAWN.clear()
first = lanes(E)[0]
kept = {n: list(line) for n, line in first.items()}
first['a'].clear()                                       # (what a caller does with its lines is its own)
check('5. asked again: the same lines, measured once', lanes(E)[0] == kept and len(measured) == 1, len(measured))
FARTHER = [track((s.start_x, s.start_y), (s.end_x + (0.5 if i == 2 else 0.0), s.end_y), uuid=s.uuid) for i, s in enumerate(THEIRS)]
for what, k in (('a track of theirs', dict(segments=FARTHER)), ('a pad', dict(more=[pad(45.0, 15.2)])), ('an end', dict(ends={**E, 'b': ((57.0, 11.0), (10.0, 6.5))}))):
    n0 = len(measured)
    k = {'ends': E, **k}
    got = lanes(**k)[0]
    PT.DRAWN.clear()
    check(f'5. {what} elsewhere: worked out anew', len(measured) == n0 + 1 and got == lanes(**k)[0], len(measured) - n0)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
