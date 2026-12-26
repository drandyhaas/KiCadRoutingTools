"""eight_ways.py -- A TRACK RUNS IN THE EIGHT DIRECTIONS, 45 degrees apart, whatever two points it joins. None is laid straight from the one to the other at the angle
they happen to stand at.

  straight(a, b)   whether the line from a to b runs in one of the eight
  turn_of(u, t)    the turn of each of the two ways from u to t: by a diagonal run and a straight one, the diagonal first or the straight
  ways(u, t)       those ways, each as its points
  turns(u, T)      the turns to many points at once
  length(u, t)     how long either way is
  drawn(pts)       the points of a way as it is drawn: a step that leaves its direction by a hair (a track drawn a little off the via beside it) runs straight but for a jog in
                   its middle
  corners(pts)     a way's points without those inside a straight run
  tracks(pts, ..)  the way through `pts` as it is drawn, one track a straight run

Points are (x, y) in mm. Which of the two ways is clear is the caller's to ask, of every other thing that stands there and as the two runs lie: where neither is, there is no way."""
import math

import numpy as np

HAIR = 1e-4         # (mm: nearer than that to one of the eight directions a line runs in it)


def straight(a, b, hair=HAIR):
    """whether the line from a to b runs in one of the eight directions, its end no farther than `hair` mm from where that leads"""
    dx, dy = abs(b[0] - a[0]), abs(b[1] - a[1])
    return min(dx, dy, abs(dx - dy)) <= hair


def turn_of(u, t):
    """[the turn of each way from u to t by one diagonal run and one straight one: the diagonal first, the straight first], or [t] where the line
    between them is one of the eight directions itself"""
    dx, dy = t[0] - u[0], t[1] - u[1]
    d = min(abs(dx), abs(dy))
    if d < HAIR or abs(abs(dx) - abs(dy)) < HAIR:
        return [tuple(t)]
    a, b = math.copysign(d, dx), math.copysign(d, dy)
    return [(u[0] + a, u[1] + b), (t[0] - a, t[1] - b)]


def ways(u, t):
    """[the points of each way from u to t: u, its turn (turn_of), t], or [[u, t]] where the line needs no turn"""
    return [[u, t]] if straight(u, t) else [[u, q, t] for q in turn_of(u, t)]


def turns(u, T):
    """([2, n, 2] turn_of the ways from `u` to each point of `T` [n, 2], [n] whether the line there is one of the eight directions itself: T's point both times)"""
    T = np.asarray(T, float).reshape(-1, 2)
    d = T - np.asarray(u, float)
    least = np.abs(d).min(1)
    one = (least < HAIR) | (np.abs(np.abs(d[:, 0]) - np.abs(d[:, 1])) < HAIR)
    run = np.copysign(least[:, None], d)
    return np.where(one[:, None], T, np.stack([u + run, T - run])), one


def length(u, t):
    """how long the way from u to t is by a diagonal run and a straight one (u, t: [n, 2] too, each to each)"""
    d = np.abs(np.asarray(t, float) - np.asarray(u, float))
    return d.max(-1) + (math.sqrt(2) - 1) * d.min(-1)


def drawn(pts):
    """the points `pts` of a way as it is drawn: each step between two that is in none of the eight directions runs in the one it is nearest to, straight or
    diagonal, but for the rest of it: a jog in its middle"""
    out = [tuple(map(float, pts[0]))]
    for q in pts[1:]:
        (x, y), (u, v) = out[-1], map(float, q)
        dx, dy = u - x, v - y
        ax, ay = abs(dx), abs(dy)
        lo, hi = min(ax, ay), max(ax, ay)
        if lo >= HAIR and hi - lo >= HAIR:
            sx, sy = math.copysign(1.0, dx), math.copysign(1.0, dy)
            if lo < hi - lo:
                # (straight, diagonal, straight)
                a = (hi - lo) / 2
                p = (x + sx * a, y) if ax > ay else (x, y + sy * a)
                r = (p[0] + sx * lo, p[1] + sy * lo)
            else:
                # (diagonal, straight, diagonal)
                a = lo / 2
                p = (x + sx * a, y + sy * a)
                r = (p[0] + sx * (hi - lo), p[1]) if ax > ay else (p[0], p[1] + sy * (hi - lo))
            out += [p, r]
        out.append((u, v))
    return out


def corners(pts):
    """`pts` with none twice running and none inside a straight run"""
    out = []
    for q in pts:
        if out and math.dist(out[-1], q) < 1e-6:
            continue
        if len(out) > 1:
            (a, b), (c, d) = out[-2:]
            if abs((c - a) * (q[1] - d) - (d - b) * (q[0] - c)) < 1e-9 and (c - a) * (q[0] - c) + (d - b) * (q[1] - d) > 0:
                out.pop()
        out.append(tuple(q))
    return out


def tracks(pts, width, layer, net, **more):
    """[the track of each straight run of the way through `pts` as it is drawn (drawn)], as the writers take them ({'start', 'end', 'width', 'layer', 'net_id'}), `more` in each"""
    run = corners(drawn(pts))
    return [{'start': a, 'end': b, 'width': width, 'layer': layer, 'net_id': net, **more} for a, b in zip(run, run[1:])]
